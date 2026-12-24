"""T033 (D64): the table map. A live map of everything on the robot cell's table, kept from camera frames.

Interface 2 of docs/live-monitoring.md:
  TableMap(specs, net=None, now=0.0, agent=None)     agent: "v4" (default, AGENT) or "v5" (step 4)
    .robot_event(ev)              D82: the controller's own pick or place, {"t", "kind": "pick" | "place", "xy", "cls"},
                                  or its command as a transfer starts ("target", "xys": its source and destination
                                  slots' xy, in order; again with the spare slot if it changes the destination)
    .update(frame) -> [Event]     called once per available frame (sim/camera_stream.Frame), oldest first
    .snapshot()    -> dict        the current map
  Event: {"t", "kind", "where", "detail"}, kind one of KINDS; t is the time the frame that gave it became available
  to the software (Frame.t_ready, simulated), detail["t_capture"] its exposure time. The map's own times (last seen,
  hidden since) are capture times: what the camera saw, and when.

Inputs at run time, and nothing else (rule 4 of docs/live-monitoring.md):
  - the frames: colour, depth (NaN = no depth), capture time and the arm's joint readings at capture;
  - the cell's configuration: the camera's mount and lens (CameraSpec, calibrated with CameraCalib.from_mount), the
    robot's own model (built from the cell's configuration with no racks: the robot's outline from its joint
    readings, as agent_id.RobotMask does), the rack types and the object geometry (sim/labware.py).
Simulator truth is never read here; tools/t033_*.py use it to score only.

How it works (docs/T033-table-map-design.md has the reasons and the numbers):
  first frame   the frozen agent's full look (agent_id.IdentificationAgent.look, v4) with the robot and the hand zone
                masked: racks, their check and mark, every slot and every object on the table. Its depth becomes
                the reference.
  every frame   the robot's outline from the joint readings, with the hand zone (the gripper and the volume an object
                held in it may take): what they hide (slots, table tiles, objects seen in part), and for how long; one
                hidden_too_long event per area hidden longer than HIDDEN_ALERT_S, and a re-check when it is seen
                again. The depth is compared with the reference pixel by pixel outside them; a change must hold
                SETTLE_S (in frames at the camera's rate) before it is judged.
  on a change   the changed area only: the racks it touches are checked at their last pose (agent_id.rack_check) and,
                if they fail, searched again near it (agent_id.rack_refit) or found anew (agent_id.find_racks); the
                mark is read for a rack first seen or moved; the slots and the table in the area get the agent's
                proposals, classifier and fixed rules (agent_id.proposals, IdentificationAgent.classify,
                agent_id.judge). The result is compared with the map's memory, which gives the events, and becomes
                the area's reference. An object the robot still hides in part waits (pending) until it is clear.
Authority (D57): the map proposes and reports; nothing that moves the robot reads it in this milestone.
supervisor/agent_id.py (v4) is frozen: it is imported, never changed.

Step 4 (agent="v5"): identification by supervisor/agent_id_v5.py (T037; read here, never changed): its holder types,
its fused ortho map of both D455 cameras (the overhead camera's window first, the corner camera's latest frame where
the overhead has no cell), its rack check ("agree": the search returns to within CHECK_AGREE_M and agree_deg(type) of
the pose, which reaches the type's floor), its marks (the L, the side tab), proposals, classifier and fixed rules. The
classifier's weights come through v5's own loader: agent_id_v5_model.pt when it exists, v4's weights (v5's
CHECKPOINT_V4) until then. The change detection, the hidden areas and the map's own rules are the same for both.
"""
import importlib
import math
import time
from collections import deque
from contextlib import contextmanager

from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

import agent_id as A
import cell_config as cfg
import labware as lw

# D82 (step 4): memory through occlusion, the robot's own transfers, the re-check on reveal
REVEAL_WINDOW_S = 3.0       # a change judged this soon after its area was seen again carries the hidden window
REVEAL_MIN_S = 0.5          # ... when the area was hidden at least this long
ENTER_MARGIN_M = 0.01       # the arm has entered a hidden area: its pinch within the area (grown by this) ...
ENTER_Z_M = 0.25            # ... and below this height (the tallest holder with an object is about 0.2 m); a table tile
ENTER_ABOVE_M = 0.03        # a slot: below the top of the tallest object its holder takes (floor + length) plus this.
                            # The controller's transits (about 0.18 m empty, 0.24 m carrying) pass over at that height
ROUTE_M = 0.03              # the pinch within this of the commanded transfer's line (source to destination, in xy) is
                            # the controller's own move: no entry (its transit carries at about 0.24 m, below ENTER_Z_M)
MOVE_LINK_S = 5.0           # a rack judged "not here" within this of a rack of its type found anew (not a first sight)
                            # has moved there: the new place can be seen before the old one is judged empty
MISSING_LOOKS = 2           # step 5: a rack judged "not here" asks this many looks, K frames apart (the first at once),
                            # at the table changes of the last MOVE_LINK_S large enough to hold a rack (FIND_MIN_SHARE)
                            # where no rack was found: its new place. moved:2 at 10 fps: r50_dst put down turned 90 deg
                            # at 58.0 s; the look at its change (its window still holding the frames of the move) found
                            # no rack, the change became the reference, and the rack was found only when the robot
                            # worked there, at 84.0 s (its 4 places before then matched to no slot)
REFIND_M = 0.03             # v5: a rack never checked is found anew within this (or its pitch + 1 cm: the finder's
                            # pose can be a pitch off on an empty rack) of where it was found first, and must "agree"
AGENT = "v4"                # step 4: the identification agent by default ("v4" or "v5"); TableMap(agent=) overrides it

KINDS = ("rack_moved", "object_new", "object_gone", "out_of_place", "hidden_too_long", "unidentified", "mark_read")

HIDDEN_ALERT_S = 5.0        # an area hidden longer than this raises one hidden_too_long event
CHANGE_M = 0.005            # a depth change larger than this (along the ray) is a change (ideal camera; the noisy
                            # camera's threshold grows with distance: change_threshold)
# Frame counts are times (the coordinator's decision on the camera rate: the D455 runs at 5, 15 or 30 fps): each is
# turned into frames at the map camera's own rate (TableMap.n_frames), the same counts as before at 30 fps.
REF_FPS = 30.0              # the rate the times below were set at (their old frame counts / REF_FPS)
SETTLE_S = 2 / REF_FPS      # a change must hold this long, and at least SETTLE_MIN frames, to be judged
SETTLE_MIN = 2              # (2 frames at 30 fps: a frame's noise alone is never a change)
BLOCK = 4                   # change regions are formed on BLOCK x BLOCK pixel blocks (about 8 mm on the table)
MIN_BLOCKS = 2              # smaller change regions are ignored (a 2 mL cryovial's cap covers about 4 blocks)
UNSETTLED_MAX = 0.05        # a region waits while more than this share of its blocks is still changing
MOVING_S = 15 / REF_FPS     # ... unless it keeps changing: a region whose blocks have mostly differed from the
MOVING_SHARE = 0.5          # reference this long (15 frames at 30 fps) in a row (rolling, sliding) is judged as it is
HELD_LEN_M = 0.17           # the hand zone: what the gripper may hold reaches this far beyond the pinch along the
HELD_R_M = 0.045            # tool axis, within this radius (the longest object: a 250 mL bottle, 155 mm; the widest
                            # the gripper takes: 70 mm); with the gripper's own outline it is not judged while there
ZONE_GROW_PX = 6            # the hand zone's outline grown by this (as agent_id.ROBOT_MASK_GROW_PX)
REGION_GROW_M = 0.12        # the ortho map of a change covers its box grown by this (a lying 250 mL bottle is
                            # 155 mm long: its proposal must not be cut at the box's edge)
SLOT_PICK_M = 0.005         # slots within this of a change's box (plus half a pitch) are identified again
FREE_KEEP_M = 0.03          # free proposals whose centre is within this of a change's box are the change's
FREE_MATCH_M = 0.04         # a free object found again within this of where it was is the same object
PENDING_GROW_M = 0.01       # an object waiting for a clear view holds the changed pixels within its radius plus this
TILE_M = 0.05               # the table outside the racks is watched as square tiles of this side
TILE_SAMPLES = 3            # per side: a tile is hidden when any of its 3 x 3 table-level points is
BASE_SKIP_M = 0.30          # tiles whose centre is closer than this to the arm's base axis are not watched for hidden
                            # alerts: the robot's own zone. The shoulder and the upper arm stand there, and in
                            # perspective they hide the table up to about 0.3 m from the axis most of the time
                            # (development: tiles at 0.18 to 0.29 m hidden 50 to 70 % of a clean job, with alerts).
                            # Changes there are still judged whenever they are seen (racks and objects in the
                            # development scenes stand at least 0.25 to 0.27 m from the axis)
FIND_MIN_SHARE = 0.12       # a change covering this share of the smallest rack's footprint may hold a rack: the
                            # finder runs on it (agent_id.find_racks keeps regions of 12 % of a footprint)
FIRST_SEEN_SHARE = 0.5      # a change whose pixels were mostly never seen before is a first sight
SHIFT_MIN_M = 0.003         # step 1 review: a rack that passes its check but whose refit pose lies this far or more
SHIFT_MIN_DEG = 1.0         # from the map's pose (or this much turned) is "rack_shifted" (informational)
SHIFT_S = 5 / REF_FPS       # a shift is confirmed by refits on separate frames over this long (5 at 30 fps, at
                            # least 2), all agreeing
SHIFT_AGREE_M = 0.0015      # within this of their mean
SHIFT_COVER = 0.4           # a shift is looked for when the changes cover this share of a rack's box (a slot's
                            # change covers far less; a moved grid changes pixels along every bar)
SHIFT_COVER_NOISY = 0.15    # a noisy camera shows a small shift at fewer bar edges (3 mm on a 50 mL rack: 0.16 to 0.33)
SHIFT_TRIES_S = 15 / REF_FPS     # frames tried, over this long, for those refits before the candidate is dropped
FINE_ITERS = 3              # step 3: a rack's pose refined by its bars (TableMap._fine_pose), this many rounds
FINE_TURN = 1.0
TARGET_LOOK_M = 0.15        # step 6: a commanded slot the map cannot match asks a look this far around it (a holder's
                            # centre lies within about 0.11 m of its corner slot)
LATE_MATCH_S = 30.0         # step 6: an unmatched pick or place is matched to a holder found within this long after it
SECOND_MAX_M = 0.010        # step 6: a rack found after the first look whose finder pose fails "agree" but whose search
                            # moved at most this (under half a pitch of either rack type) and reached the type's floor
                            # gets one more search from the searched pose (_reidentify, part 2)
FINE_YAW_MAX_DEG = 3.0      # step 6: a rack placed anew takes the bars' turn when it is within this of the search's
FINE_MIN_CELLS = 20         # ... while both bar directions show at least this many cells
# step 2 review: hidden_too_long is sent per connected hidden area ("region"), not per slot or tile
LINK_M = 0.08               # hidden areas whose centres lie this close are one region (tiles 0.05 m, pitches 0.036
                            # and 0.050 m, a slot to the tile beside its rack about 0.065 m)
GROUP_SETTLE_S = 0.5        # a region's notice waits until no area has joined it for this long ...
GROUP_MAX_WAIT_S = 1.0      # ... or at most this long after its first area was due
# step 3: the D455 (sim/camera_stream.py "d455"; T032, T036). An ideal camera keeps every step 2 rule unchanged.
NOISE_K_S = 10 / REF_FPS    # a noisy camera's depth is judged over its frames of this long, and at least
NOISE_K_MIN = 10            # this many (K: 10 at 30, 10 and 5 fps): the window is a sample of the noise, so it needs
                            # frames, not time (development: K = 3 at 10 fps gave 35 changes in a static 10 s scene
                            # against 2; the noise is drawn per frame); the robot masked in each frame:
                            # the nearest reading per pixel is the depth judged, the farthest bounds the reference
                            # (clear plastic flickers between its own depth, the depth behind it and no depth)
CHANGE_NOISY_M = 0.006      # a noisy camera's change: nearer than the reference, or farther than its farthest, by this
BLOCK_SHARE = 0.25          # a noisy camera's block changes when this share of its pixels does (scattered outliers
                            # do not); a block is unsettled when half its changed pixels are
EVID_MIN = 6                # a noisy camera: a slot's or a table object's state changes only with this many changed
BLOCKED_QUIET_S = 60 / REF_FPS  # a slot whose reading went back to the map's within this long asks no second look
BLOCKED_AGREE = 3           # ... unless this many looks, K frames apart, all give the same new state
EVID_FREE_M = 0.04          # pixels of the right kind within the slot (or EVID_FREE_M of the object): no depth change,
                            # no state change, so an identification that flickers under the noise stays as it was
MIN_BLOCKS_NOISY = 3        # a noisy camera's change region: 3 blocks, or 2 blocks holding MIN_PIXELS_NOISY changed
MIN_PIXELS_NOISY = 14       # pixels (a cryovial's cap is about 22 pixels from 1.6 m)
FLY_STEP_M, FLY_GAP_M = 0.010, 0.004   # identification: a pixel between the two sides of a depth step (3 x 3 range
                            # above FLY_STEP_M, FLY_GAP_M from both) is a mixed reading and is dropped
NOISY_KEEP_MIN = 0.75       # a noisy camera: a rack failing its check whose search finds no better pose within
NOISY_KEEP_M = 0.005        # NOISY_KEEP_M, with the check still at NOISY_KEEP_MIN or more, has not moved: kept as it is
                            # (full 15 mL racks of clear tubes check at 0.83 to 0.88 under the D455; a shift of 3 mm
                            # or more is rack_shifted's to find, confirmed over frames)
MOVE_COVER_NOISY = 0.4      # a noisy camera: a rack failing its check is looked at as moved or gone only when the
                            # changes cover this share of its box (a rack taken away or moved changes all of it)
LATE_MAX_M = 0.006          # a noisy camera: a rack first checked late stays within this of where it was found (a full
                            # 15 mL rack of clear tubes passed the check 20 mm off, at a wrong row)
RACK_AGREE_M = 0.003       # a noisy camera: two looks agree on a rack's new pose within this
NOISY_KEEP_S = 30 / REF_FPS     # such a rack touched again within this long, its check no worse, is not searched
FIRST_AGREE = 2             # step 5, v5 on a noisy camera: a slot the first look finds out of place (or unidentified) is
                            # alerted only when this many looks, K frames apart, agree; a look that does not find it out
                            # of place ends the wait silently (removed:0 at 10 fps: an empty slot of the empty r15_dst
                            # read once as a low-confidence cryovial, then empty at every later look)
SMOOTH_CELLS, SMOOTH_RANGE_M = 9, 0.008   # identification: each ortho cell's height is the mean of the cells within
                            # SMOOTH_CELLS x SMOOTH_CELLS (22 mm) whose height is within SMOOTH_RANGE_M of its own (edges kept)


def change_threshold(depth, noise="ideal"):
    """The depth change that counts at each pixel. Ideal camera: CHANGE_M. A noisy camera (step 3): CHANGE_NOISY_M
    against the reference's window (the static part of the D455 noise is in both and cancels; the nearest of
    K frames leaves about 1 mm of the temporal part, development measurement on the table)."""
    return CHANGE_M if noise == "ideal" else CHANGE_NOISY_M


def _robot_model():
    """The robot's own model from the cell's configuration (table, arm, gripper, cameras; no racks, no objects):
    the controller's knowledge, as the planner's. Not the running simulation."""
    import cell
    return cell.build_spec(racks={})[0].compile()


def _ev(t, kind, where, **detail):
    return {"t": round(float(t), 4), "kind": kind, "where": where, "detail": detail}


def smooth_heights(Z, k=SMOOTH_CELLS, rng=SMOOTH_RANGE_M):
    """Step 3 (D455): an edge-keeping mean of an ortho height map: each seen cell becomes the mean of the seen cells
    within k x k whose height is within rng of its own. Flat surfaces (the table, a bar, a cap) lose most of the
    noise; a step (an object's edge, a bar over a hole) is kept. Only the box holding seen cells is computed."""
    ok = np.isfinite(Z)
    if not ok.any():
        return Z
    ii, jj = np.nonzero(ok)
    a0, a1, b0, b1 = ii.min(), ii.max() + 1, jj.min(), jj.max() + 1
    sub = Z[a0:a1, b0:b1].astype(np.float32)
    r = k // 2
    pad = np.pad(sub, r, constant_values=np.nan)
    acc = np.zeros(sub.shape, np.float32)
    n = np.zeros(sub.shape, np.float32)
    H, W = sub.shape
    for i in range(k):
        for j in range(k):
            nb = pad[i:i + H, j:j + W]
            m = np.abs(nb - sub) <= rng
            acc += np.where(m, nb, 0.0)
            n += m
    out = Z.copy()
    out[a0:a1, b0:b1] = np.where(np.isfinite(sub) & (n > 0), acc / np.maximum(n, 1), np.nan)
    return out


class SmoothOrtho(A.Ortho):
    """agent_id.Ortho with its height map smoothed (smooth_heights): the D455 camera's identification input."""

    def __init__(self, P, rgb):
        super().__init__(P, rgb)
        self.Z = smooth_heights(self.Z)


@contextmanager
def _ortho_class(cls):
    """agent_id.IdentificationAgent.look builds its ortho map as agent_id.Ortho: for the first look of a noisy camera,
    that name is SmoothOrtho during the call, and back after it. agent_id.py itself is not changed."""
    old = A.Ortho
    A.Ortho = cls
    try:
        yield
    finally:
        A.Ortho = old


class TableMap:
    """The live map. One instance per cell; frames from one fixed RGB-D camera (step 1: the overhead camera)."""

    def __init__(self, specs, net=None, now=0.0, agent=None):
        specs = list(specs)
        if not specs:
            raise ValueError("TableMap needs a camera")
        self.agent_name = agent or AGENT
        if self.agent_name not in ("v4", "v5"):
            raise ValueError("agent is v4 or v5")
        self.v5 = self.agent_name == "v5"
        self.A = importlib.import_module("agent_id_v5") if self.v5 else A    # identification (v4: agent_id itself)
        self.types = self.A.RACK_TYPES if self.v5 else lw.RACK_TYPES          # the holder types the agent knows
        self.model = None                    # the classifier's weights (set at the first look)
        self.spec = s = specs[0]             # the map's camera; any further camera only says what it sees (step 3)
        self.calib = self.A.CameraCalib.from_mount(s.pos, s.target, s.fovy_deg, s.size, s.roll_deg)
        self.noisy = s.noise != "ideal"
        self.fps = float(s.fps)
        self.K = self.n_frames(NOISE_K_S, NOISE_K_MIN) if self.noisy else 1
        self.n_settle = self.n_frames(SETTLE_S, SETTLE_MIN)
        self.n_moving = self.n_frames(MOVING_S)
        self.n_shift = self.n_frames(SHIFT_S, 2)          # an agreement needs two refits
        self.n_shift_tries = max(self.n_frames(SHIFT_TRIES_S), self.n_shift)
        self.n_quiet = self.n_frames(BLOCKED_QUIET_S)
        self.n_keep = self.n_frames(NOISY_KEEP_S)
        self.extra = {}
        for e in specs[1:]:
            self.extra[e.name] = {"spec": e, "calib": self.A.CameraCalib.from_mount(e.pos, e.target, e.fovy_deg,
                                                                                    e.size, e.roll_deg),
                                  "w": e.size[0], "h": e.size[1], "occl": None, "apix": None, "frames": 0,
                                  "depth": None, "rgb": None, "plane": None}     # v5: its latest frame, fused
        self.net = net
        # v5: its classifier (torch and the weights) loaded now, before the first frame, not in the first look
        self._v5_ready = self._v5_agent() if self.v5 else None
        self.now0 = self.t = float(now)
        self.robot = A.RobotMask(_robot_model())
        rm = self.robot.m
        self._jid = [rm.joint(j).id for j in cfg.ARM_JOINTS]
        self._hand = [g for g in self.robot.local if rm.body(int(rm.geom_bodyid[g])).name.startswith("gripper/")]
        self._pinch = rm.site(cfg.PINCH_SITE).id
        self._wrist = rm.body("wrist_3_link").id
        self.w, self.h = s.size
        assert self.w % BLOCK == 0 and self.h % BLOCK == 0
        self.watch = self._table_pixels()
        self.ref = np.full((self.h, self.w), np.nan, np.float32)     # the depth each pixel showed when last judged
        self.ref_far = np.full((self.h, self.w), np.nan, np.float32)  # noisy camera: the farthest of that window
        self.far = None
        self.prev = np.full((self.h, self.w), np.nan, np.float32)
        self.prev_lost = np.zeros((self.h, self.w), bool)
        self.count = np.zeros((self.h, self.w), np.int16)            # frames a pixel's change has held
        self.age = np.zeros((self.h, self.w), np.int16)              # frames a pixel has differed from the reference
        self.hold = np.zeros((self.h, self.w), bool)                 # changed pixels of objects pending a clear view
        self.buf = deque(maxlen=self.K)
        self.win = None          # noisy camera: the last K depth frames, the robot masked in each
        self.agent = None
        self.plane = (0.0, 0.0, 0.0)
        self.racks = []          # the agent's rack records, plus present and last_seen_t
        self.slots = {}          # (rack index, i, j) -> {class, conf, pose, out_of_place, reason}; class None: unknown
        self.free = []           # free objects: {centre, class, conf, pose, out_of_place, reason, last_seen_t}
        self.pending = []        # objects seen in part: {where, centre, rad, z0, since, idx, alerted}
        self.recheck = set()     # racks that failed their check while partly hidden: checked again when clear
        self.shift_watch = {}    # rack index -> {"est": [(centre, yaw)], "tries": n}: a shift being confirmed
        self.force_boxes = []    # areas to identify at the next frame (a shifted rack's slots)
        self.tent = {}           # noisy camera: slot classes waiting for a second look
        self.recent_big = []     # step 5: (t, box) of the table changes that could hold a rack, the last MOVE_LINK_S
        self.missing_looks = []  # ... (frame due, box): looks asked for a rack judged "not here"
        self.first_hold = {}     # step 5 (v5, noisy camera): slot key -> {"rec", "n"}, a first-look alert held for its
                                 # second look
        self._evid = None
        self._change_boxes = []
        self.looks = {}          # noisy camera: how many times each slot was identified
        self.blocked = {}        # noisy camera: slot class changes without depth evidence, and their looks
        self.flicker = {}        # ... and when a slot last went back to the map's class (no second looks asked soon)
        self.akeys, self.astate = [], {}     # watched areas (slots, tiles) and their visibility memory
        self.ahidden = np.zeros(0, bool)
        self.ahalf = np.zeros(0)
        self.aenter = np.zeros(0)
        self.pinch_now = None    # D82: the pinch's position at the last frame (from the joint readings)
        self.robot_log = []      # D82: the controller's transfers, as given, and the slot each matched
        self.robot_unmatched = []   # step 6: picks and places not matched yet (their holder not held): _match_late
        self.robot_target = set()   # D82: the slots of the transfer the controller is commanded to make now
        self.robot_route = None     # ... and their xy in order (source, destination): the line its pinch follows
        self.needed = set()      # D82: areas a job has needed (commanded): a never-seen one may raise a notice
        self.out_of_view = 0
        self.events = []
        self.frames = 0
        self.times = {"frame": [], "frame_cpu": [], "reidentify": [], "reidentify_cpu": [], "initial": None,
                      "extra": [], "extra_cpu": []}   # wall and CPU seconds
        self.notices = 0
        self.last_timing = {}
        self.initial_report = None

    # --- geometry --------------------------------------------------------------------------------------------------
    def _project(self, X, cam=None):
        """World points (n, 3) to flat pixel indices (-1 outside the image) of the map's camera or another one."""
        calib, w, h = (self.calib, self.w, self.h) if cam is None else (cam["calib"], cam["w"], cam["h"])
        c = (np.asarray(X, float) - calib.pos) @ calib.rot
        u = np.round(calib.cx + calib.f * c[:, 0] / -c[:, 2]).astype(int)
        v = np.round(calib.cy - calib.f * c[:, 1] / -c[:, 2]).astype(int)
        ok = (u >= 0) & (u < w) & (v >= 0) & (v < h) & (c[:, 2] < 0)
        return np.where(ok, v * w + u, -1)

    def _points(self, idx, dvals):
        """World points of the flat pixel indices idx at depths dvals, heights from this map's table plane."""
        rx, ry = self.calib._rx.ravel()[idx], self.calib._ry.ravel()[idx]
        P = np.stack([rx * dvals, ry * dvals, -dvals], axis=-1) @ self.calib.rot.T + self.calib.pos
        a, b, c = self.plane
        P[:, 2] -= a * P[:, 0] + b * P[:, 1] + c
        return P

    def _table_pixels(self):
        """Pixels whose ray meets the table (|x|, |y| < HALF at z = 0), grown by 12 px for objects at its edge."""
        R, rx, ry = self.calib.rot, self.calib._rx, self.calib._ry
        ray = [rx * R[i, 0] + ry * R[i, 1] - R[i, 2] for i in range(3)]
        k = -self.calib.pos[2] / ray[2]
        x, y = self.calib.pos[0] + k * ray[0], self.calib.pos[1] + k * ray[1]
        on = (np.abs(x) < A.HALF) & (np.abs(y) < A.HALF) & (k > 0)
        return ndimage.binary_dilation(on, iterations=12)

    def _robot_mask(self, calib, q):
        """agent_id.RobotMask.mask, the same pixels for less work (step 4 profiling): the outlines are drawn as there,
        and the dilation by agent_id.ROBOT_MASK_GROW_PX runs only on their box grown by more than that (outside it the
        dilation cannot reach; at the image's edge the box's edge is the image's, as in the full dilation)."""
        from PIL import Image, ImageDraw
        rb = self.robot
        m, d = rb.m, rb.d
        for j, v in q.items():
            d.qpos[m.jnt_qposadr[j]] = v
        rb.mujoco.mj_kinematics(m, d)
        img = Image.new("1", (calib.w, calib.h), 0)
        dr = ImageDraw.Draw(img)
        for g, loc in rb.local.items():
            W = loc @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
            c = (W - calib.pos) @ calib.rot
            uv = np.column_stack([calib.cx + calib.f * c[:, 0] / -c[:, 2], calib.cy - calib.f * c[:, 1] / -c[:, 2]])
            try:
                h = rb.hull(uv)
                dr.polygon([tuple(p) for p in uv[h.vertices]], fill=1)
            except Exception:  # noqa: BLE001 (a degenerate outline: its points' box)
                dr.rectangle([*uv.min(axis=0), *uv.max(axis=0)], fill=1)
        mk = np.array(img, bool)
        rows, cols = np.flatnonzero(mk.any(axis=1)), np.flatnonzero(mk.any(axis=0))
        out = np.zeros_like(mk)
        if len(rows):
            g = A.ROBOT_MASK_GROW_PX + 1
            r0, r1 = max(rows[0] - g, 0), min(rows[-1] + g + 1, mk.shape[0])
            c0, c1 = max(cols[0] - g, 0), min(cols[-1] + g + 1, mk.shape[1])
            out[r0:r1, c0:c1] = ndimage.binary_dilation(mk[r0:r1, c0:c1], iterations=A.ROBOT_MASK_GROW_PX)
        return out

    def _occlusion(self, joints, cam=None):
        """What the camera cannot judge in this frame, from the arm's joint readings and the robot's model: the robot's
        outline (agent_id.RobotMask) and the hand zone, the convex outline of the gripper with the volume an object
        held in it may take (a cylinder of HELD_R_M along the tool axis, up to HELD_LEN_M beyond the pinch). A held
        object is not in the robot's model: without the zone it would be judged as an object on the table."""
        from PIL import Image, ImageDraw
        calib, W, H = (self.calib, self.w, self.h) if cam is None else (cam["calib"], cam["w"], cam["h"])
        mask = self._robot_mask(calib, dict(zip(self._jid, joints)))
        d = self.robot.d                     # the private model, placed by mask() at these joints
        pts = [self.robot.local[g] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] for g in self._hand]
        pinch = d.site_xpos[self._pinch]
        if cam is None:
            self.pinch_now = pinch.copy()
        ax = pinch - d.xpos[self._wrist]
        ax = ax / max(np.linalg.norm(ax), 1e-9)
        e1 = np.cross(ax, [1.0, 0.0, 0.0] if abs(ax[0]) < 0.9 else [0.0, 1.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(ax, e1)
        ring = [HELD_R_M * (math.cos(a) * e1 + math.sin(a) * e2) for a in np.linspace(0, 2 * math.pi, 13)[:-1]]
        pts.append(np.array([pinch + s * ax + r for s in np.linspace(-0.02, HELD_LEN_M, 5) for r in ring]))
        c = (np.concatenate(pts) - calib.pos) @ calib.rot
        c = c[c[:, 2] < -1e-3]
        uv = np.column_stack([calib.cx + calib.f * c[:, 0] / -c[:, 2], calib.cy - calib.f * c[:, 1] / -c[:, 2]])
        grow = ZONE_GROW_PX * np.array([(math.cos(a), math.sin(a)) for a in np.linspace(0, 2 * math.pi, 9)[:-1]])
        uv = (uv[:, None, :] + grow[None]).reshape(-1, 2)
        img = Image.new("1", (W, H), 0)
        try:
            hull = self.robot.hull(uv)
            ImageDraw.Draw(img).polygon([tuple(p) for p in uv[hull.vertices]], fill=1)
        except Exception:  # noqa: BLE001 (a degenerate outline: its points' box)
            ImageDraw.Draw(img).rectangle([*uv.min(axis=0), *uv.max(axis=0)], fill=1)
        return mask | np.array(img, bool)

    def _footprint(self, r, grow=0.0):
        rt = self.types[r["type"]]
        return A._rot2(r["yaw"]), np.asarray(r["centre"], float), rt.size_xy[0] / 2 + grow, rt.size_xy[1] / 2 + grow

    def _rack_box(self, r, grow=0.0):
        R, c, hw, hd = self._footprint(r, grow)
        corners = c + np.array([[sx * hw, sy * hd] for sx in (-1, 1) for sy in (-1, 1)]) @ R.T
        return (*corners.min(axis=0), *corners.max(axis=0))

    def _in_rack(self, xy, grow=0.0):
        """Index of the present rack whose footprint (grown) holds xy, or None."""
        for k, r in enumerate(self.racks):
            if r["present"]:
                R, c, hw, hd = self._footprint(r, grow)
                lx, ly = (np.asarray(xy, float) - c) @ R
                if abs(lx) <= hw and abs(ly) <= hd:
                    return k
        return None

    # --- watched areas: the slots of the racks, the tiles of the table ---------------------------------------------
    def _build_areas(self):
        """Every slot of every present, checked rack and every table tile outside the racks and the arm's base, with
        the pixels whose occlusion hides it: for a slot, its column up to agent_id.HIDDEN_TOP_M (as
        agent_id.hidden_by_mask samples it); for a tile, its surface (TILE_SAMPLES x TILE_SAMPLES points). Areas the
        camera cannot see at all are not watched. An area that is still there keeps its memory."""
        keys, samples, centres = [], [], []
        ring = [(math.cos(a), math.sin(a)) for a in np.linspace(0, 2 * math.pi, 9)[:-1]] + [(0.0, 0.0)]
        for k, r in enumerate(self.racks):
            if not (r["present"] and r["checked"]):
                continue
            rt = self.types[r["type"]]
            for (i, j), c in A.slot_centres(rt, r["centre"], r.get("yaw_full", r["yaw"])).items():
                keys.append(("slot", k, i, j))
                samples.append([(c[0] + rt.pitch / 2 * a, c[1] + rt.pitch / 2 * b, z) for a, b in ring
                                for z in np.linspace(rt.base_t, A.HIDDEN_TOP_M, 3)])
                centres.append((c[0], c[1], rt.grid_z))
        n = int(round(2 * A.HALF / TILE_M))
        q = (np.arange(TILE_SAMPLES) - (TILE_SAMPLES - 1) / 2) * TILE_M / TILE_SAMPLES
        for ti in range(n):
            for tj in range(n):
                x, y = -A.HALF + (ti + 0.5) * TILE_M, -A.HALF + (tj + 0.5) * TILE_M
                if math.hypot(x, y) < BASE_SKIP_M or self._in_rack((x, y), A.RACK_MARGIN_M) is not None:
                    continue
                keys.append(("tile", ti, tj))
                samples.append([(x + a, y + b, 0.0) for a in q for b in q])
                centres.append((x, y, 0.0))
        S = max(len(s) for s in samples)
        pix = np.full((len(keys), S), -1, np.int64)
        for a, s in enumerate(samples):
            pix[a, :len(s)] = self._project(np.array(s))
        seen = self._project(np.array(centres)) >= 0
        for cam in self.extra.values():         # the same samples in each other camera's image (-1: outside it)
            cp = np.full((len(keys), S), -2, np.int64)
            for a, s in enumerate(samples):
                cp[a, :len(s)] = self._project(np.array(s), cam)
            cam["apix"] = cp[seen]
        self.out_of_view = int(sum(1 for k, ok in zip(keys, seen) if not ok and k[0] == "tile"))
        self.akeys = [k for k, ok in zip(keys, seen) if ok]
        self.apix = pix[seen]
        self.acentre = np.array(centres)[seen, :2]
        self.aindex = {k: a for a, k in enumerate(self.akeys)}
        self.arack = np.array([k[1] if k[0] == "slot" else -1 for k in self.akeys])
        self.ahalf = np.array([self._area_half(a) for a in range(len(self.akeys))])
        self.aenter = np.array([self._area_enter_z(a) for a in range(len(self.akeys))])
        old = self.astate
        self.astate = {k: old.get(k, {"last_seen_t": None, "hidden_since": self.t, "alerted": False})
                       for k in self.akeys}
        self.ahidden = np.array([self.astate[k]["hidden_since"] is not None for k in self.akeys])

    def _on_route(self, p):
        """D82: is the pinch (xy) on the commanded transfer: within ROUTE_M of the line through its slots?"""
        if self.robot_route is None:
            return False
        pts = self.robot_route
        if len(pts) == 1:
            return float(np.hypot(*(p - pts[0]))) <= ROUTE_M
        for a, b in zip(pts[:-1], pts[1:]):
            ab = b - a
            u = 0.0 if not ab.any() else float(np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0))
            if float(np.hypot(*(p - a - u * ab))) <= ROUTE_M:
                return True
        return False

    def n_frames(self, seconds, least=1):
        """A time in frames at the map camera's rate, rounded half up (the old counts exactly at 30 fps)."""
        return max(least, int(math.floor(seconds * self.fps + 0.5 + 1e-9)))

    def _areas(self, t, occl):
        """Visibility memory of the areas and the pending objects: last seen, hidden since, one alert per long hide.
        Returns (events, boxes to identify now: areas seen again after an alert, pending objects now clear, and the
        released pixels of those objects)."""
        hid = np.append(occl.ravel(), False)[self.apix].any(axis=1)
        for cam in self.extra.values():          # step 3: an area is seen when any camera sees it clear of the robot
            if cam["occl"] is None or cam["apix"] is None:
                continue                         # no frame from that camera yet: it sees nothing
            ap = cam["apix"]
            hid &= (ap == -1).any(axis=1) | np.append(cam["occl"].ravel(), False)[np.where(ap >= 0, ap, -1)].any(axis=1)
        ev, boxes, released = [], [], []
        for a in np.nonzero(hid != self.ahidden)[0]:
            st = self.astate[self.akeys[a]]
            if hid[a]:
                st.update(hidden_since=t, entered_t=None, explained_t=None)
            else:
                # D82: seen again. What the map holds there is compared with what is seen now: the depth against the
                # reference kept from before (every frame), and a look when the area was long hidden (alerted) or
                # the arm went into it with no transfer of the controller's to explain it
                entered = st.get("entered_t") is not None and st.get("explained_t") is None
                st["reveal"] = {"seen_before": st["last_seen_t"], "seen_again": t, "entered": entered,
                                "hidden_s": None if st["hidden_since"] is None else t - st["hidden_since"]}
                k_ = self.akeys[a]
                never = k_[0] == "slot" and self.slots.get(k_[1:], {}).get("class") is None
                if st["alerted"] or entered or never:     # never seen (unknown): look now it is visible
                    boxes.append(self._area_box(a))
                st.update(hidden_since=None, alerted=False, entered_t=None)
        if self.pinch_now is not None and hid.any() and self.pinch_now[2] < ENTER_Z_M \
                and not self._on_route(self.pinch_now[:2]):
            # the pinch low in a hidden area, away from the controller's commanded transfer: an unexplained entry
            # (on that transfer's line, at its source or destination, the command explains it, for the neighbours
            # the margin also reaches as well)
            p = self.pinch_now
            inside = hid & (np.abs(self.acentre[:, 0] - p[0]) <= self.ahalf + ENTER_MARGIN_M) & (
                np.abs(self.acentre[:, 1] - p[1]) <= self.ahalf + ENTER_MARGIN_M) & (p[2] < self.aenter)
            for a in np.nonzero(inside)[0]:
                if self.astate[self.akeys[a]].get("entered_t") is None:
                    self.astate[self.akeys[a]]["entered_t"] = t
        self.ahidden = hid
        for a in np.nonzero(~hid)[0]:
            self.astate[self.akeys[a]]["last_seen_t"] = t
        for k, r in enumerate(self.racks):       # a rack is seen when none of its slots is hidden
            mine = self.arack == k
            if r["present"] and mine.any() and not hid[mine].any():
                r["last_seen_t"] = t
        ev += self._notices(t, hid)
        still = []
        for p in self.pending:
            if not self.A.hidden_by_mask(occl, self.calib, p["centre"], p["rad"], p["z0"], A.HIDDEN_TOP_M):
                self.hold.ravel()[p["idx"]] = False
                if len(p["idx"]):
                    released.append(p["idx"])
                c, r = p["centre"], p["rad"]
                boxes.append((c[0] - r, c[1] - r, c[0] + r, c[1] + r))
                continue
            if not p["alerted"] and t - p["since"] > HIDDEN_ALERT_S:
                p["alerted"] = True
                ev.append(_ev(t, "hidden_too_long", p["where"], hidden_since=round(p["since"], 4),
                              alert_after_s=HIDDEN_ALERT_S, pending=True))
            still.append(p)
        self.pending = still
        return ev, boxes, released

    def _never_seen_unneeded(self, a):
        """D82: an area never seen (hidden from every camera since the map started) that no job has needed: a slot
        of unknown class no transfer was commanded at, or a table tile no commanded place fell on. It is looked at
        when visible, and raises no hidden_too_long."""
        k = self.akeys[a]
        if self.astate[k]["last_seen_t"] is not None or k in self.needed:
            return False
        return k[0] != "slot" or self.slots.get(k[1:], {}).get("class") is None

    def _notices(self, t, hid):
        """Step 2 review: one hidden_too_long per connected hidden area (a region: areas hidden longer than
        HIDDEN_ALERT_S whose centres lie within LINK_M of each other). A region is reported when it holds an area not
        reported yet, once no area has joined it for GROUP_SETTLE_S (at most GROUP_MAX_WAIT_S after its first area was
        due), with every slot and tile in it; it is reported again only when it changes (an area joins it). An area
        seen again leaves its region."""
        long_ = np.array([a for a in np.nonzero(hid)[0]
                          if t - self.astate[self.akeys[a]]["hidden_since"] > HIDDEN_ALERT_S
                          and not self._never_seen_unneeded(a)], np.int64)
        if not len(long_) or all(self.astate[self.akeys[a]]["alerted"] for a in long_):
            return []
        C = self.acentre[long_]
        D = np.hypot(C[:, None, 0] - C[None, :, 0], C[:, None, 1] - C[None, :, 1]) <= LINK_M
        i, j = np.nonzero(D)
        _, lab = connected_components(coo_matrix((np.ones(len(i)), (i, j)), shape=(len(long_), len(long_))),
                                      directed=False)
        ev = []
        for g in range(lab.max() + 1):
            mem = long_[lab == g]
            st = [self.astate[self.akeys[a]] for a in mem]
            new = [x for x in st if not x["alerted"]]
            if not new:
                continue
            due = [x["hidden_since"] + HIDDEN_ALERT_S for x in new]
            if t - max(due) < GROUP_SETTLE_S and t - min(due) < GROUP_MAX_WAIT_S:
                continue
            for x in st:
                x["alerted"] = True
            half = np.array([self._area_half(a) for a in mem])
            lo = (self.acentre[mem] - half[:, None]).min(axis=0)
            hi = (self.acentre[mem] + half[:, None]).max(axis=0)
            region = {"centre": [round(float(v), 3) for v in (lo + hi) / 2],
                      "size": [round(float(v), 3) for v in hi - lo]}
            self.notices += 1
            ev.append(_ev(t, "hidden_too_long", {"kind": "region", **region},
                          hidden_since=round(min(x["hidden_since"] for x in st), 4), alert_after_s=HIDDEN_ALERT_S,
                          region=region, slots=[self._where(self.akeys[a]) for a in mem],
                          areas=len(mem), new_areas=len(new)))
        return ev

    def _area_half(self, a):
        k = self.akeys[a]
        return self.types[self.racks[k[1]]["type"]].pitch / 2 if k[0] == "slot" else TILE_M / 2

    def _area_enter_z(self, a):
        """D82: the pinch below this height over the area may have entered it: a slot's holder floor plus the
        length of the tallest object it takes, plus ENTER_ABOVE_M; a table tile ENTER_Z_M."""
        k = self.akeys[a]
        if k[0] != "slot":
            return ENTER_Z_M
        rt = self.types[self.racks[k[1]]["type"]]
        return rt.base_t + rt.tube.length + ENTER_ABOVE_M

    def _area_box(self, a):
        x, y = self.acentre[a]
        k = self.akeys[a]
        half = self.types[self.racks[k[1]]["type"]].pitch / 2 if k[0] == "slot" else TILE_M / 2
        return (x - half, y - half, x + half, y + half)

    def _where(self, key):
        if key[0] == "slot":
            r = self.racks[key[1]]
            rt = self.types[r["type"]]
            c = A.slot_centres(rt, r["centre"], r.get("yaw_full", r["yaw"]))[(int(key[2]), int(key[3]))]
            return {"kind": "slot", "rack": key[1], "type": r["type"], "slot": [int(key[2]), int(key[3])],
                    "centre": [round(float(c[0]), 4), round(float(c[1]), 4)]}
        x, y = -A.HALF + (key[1] + 0.5) * TILE_M, -A.HALF + (key[2] + 0.5) * TILE_M
        return {"kind": "table", "tile": [key[1], key[2]], "centre": [round(x, 3), round(y, 3)]}

    # --- the first frame: the agent's full look ---------------------------------------------------------------------
    # --- step 4: the v5 agent ------------------------------------------------------------------------------------
    def _v5_agent(self):
        """v5's classifier through v5's own loader: its trained weights (agent_id_v5.CHECKPOINT) once T037 step 2 has
        them, v4's (agent_id_v5.CHECKPOINT_V4) until then. A net given to the map is used as it is."""
        V = self.A
        if self.net is not None:
            self.model = "given"
            return V.IdentificationAgent(self.calib, net=self.net)
        if Path(V.CHECKPOINT).exists():
            self.model = Path(V.CHECKPOINT).name + " (v5)"
            return V.IdentificationAgent(self.calib, net=V.shared_net())
        self.model = Path(V.CHECKPOINT_V4).name + " (v4's weights in v5, until v5's are trained)"
        return V.IdentificationAgent(self.calib, checkpoint=V.CHECKPOINT_V4)

    def _views(self, occl):
        """v5: the cameras' robot masks, for agent_id_v5.hidden_in_all (hidden: every camera hides it)."""
        views = [{"calib": self.calib, "mask": occl}]
        views += [{"calib": c["calib"], "mask": c["occl"]} for c in self.extra.values() if c["occl"] is not None]
        return views

    def _v5_view(self, calib, depth, rgb, mask, plane, ideal, box=None):
        """v5: one camera's points in the table frame as agent_id_v5.views_points gives them (its mixed readings
        dropped, the robot masked, heights from the table plane), their colours and depth noise. box (u0, u1, v0, v1):
        only that image part (the rest no point)."""
        V = self.A
        H, W = depth.shape
        u0, u1, v0, v1 = box if box is not None else (0, W, 0, H)
        P = np.full((H, W, 3), np.nan)
        sig = np.zeros((H, W), np.float32)
        if u1 > u0 and v1 > v0:
            d = depth[v0:v1, u0:u1]
            d = d if ideal or not V.FLYING else V.drop_flying(d)
            fin = np.isfinite(d)
            rx, ry = calib._rx[v0:v1, u0:u1], calib._ry[v0:v1, u0:u1]
            Q = np.full(d.shape + (3,), np.nan)
            Q[fin] = np.stack([rx[fin] * d[fin], ry[fin] * d[fin], -d[fin]], axis=-1) @ calib.rot.T + calib.pos
            P[v0:v1, u0:u1] = Q
            if not ideal:
                sig[v0:v1, u0:u1] = V.depth_sigma(calib, np.where(fin, d, 0.0))
        P = P.reshape(-1, 3)
        if mask is not None:
            P[mask.reshape(-1)] = np.nan
        if plane is None:
            P, plane = V.level(P)
        else:
            a, b, c0 = plane
            P[:, 2] -= a * P[:, 0] + b * P[:, 1] + c0
        return (P, rgb, sig.reshape(-1)), plane

    def _box_pixels(self, calib, w, h, boxes, grow):
        """The image part (u0, u1, v0, v1) of a camera that can hold the boxes, up to the robot's height."""
        X = np.array([(x, y, z) for x0, y0, x1, y1 in boxes for x in (x0 - grow, x1 + grow)
                      for y in (y0 - grow, y1 + grow) for z in (0.0, A.ROBOT_ABOVE_M)])
        c = (X - calib.pos) @ calib.rot
        u = calib.cx + calib.f * c[:, 0] / -c[:, 2]
        v = calib.cy - calib.f * c[:, 1] / -c[:, 2]
        return (int(max(0, u.min() - 4)), int(min(w, u.max() + 5)), int(max(0, v.min() - 4)), int(min(h, v.max() + 5)))

    def _fused(self, depth, occl, rgb, boxes=None, grow=0.0):
        """v5: the fused ortho map (agent_id_v5.FusedOrtho, the overhead camera first) of the points within grow of
        the boxes (None: everything), and its cells below ROBOT_ABOVE_M with their colours (the finder's and the mark
        reader's input, as agent_id_v5.locate)."""
        V = self.A
        ideal = not self.noisy
        cams = [(self.calib, depth, rgb, occl, self.w, self.h, None)]
        cams += [(c["calib"], c["depth"], c["rgb"], c["occl"], c["w"], c["h"], c)
                 for c in self.extra.values() if c["depth"] is not None]
        views = []
        for k, (calib, d, col, mask, w, h, holder) in enumerate(cams):
            box = None if boxes is None else self._box_pixels(calib, w, h, boxes, grow)
            plane = self.plane if k == 0 else holder["plane"]
            (P, col_, sig), plane = self._v5_view(calib, d, col, mask, plane if boxes is not None else None,
                                                   ideal, box)
            if boxes is None:                    # the first look: each camera's table plane, kept
                if k == 0:
                    self.plane = plane
                else:
                    holder["plane"] = plane
            if boxes is not None:
                keep = np.zeros(len(P), bool)
                for x0, y0, x1, y1 in boxes:
                    keep |= ((P[:, 0] >= x0 - grow) & (P[:, 0] <= x1 + grow)
                             & (P[:, 1] >= y0 - grow) & (P[:, 1] <= y1 + grow))
                P[~keep] = np.nan
            views.append((P, col_, sig))
        om = V.FusedOrtho(views, "first", V.SMOOTH)
        Pm, Cm = om.points()
        sel = Pm[:, 2] < V.ROBOT_ABOVE_M
        return om, Pm[sel], Cm[sel]

    def _agree(self, om, rt, r):
        """v5's rack check ("agree", as agent_id_v5.locate): its search (rack_refit) returns to within CHECK_AGREE_M and
        the type's turn limit (agent_id_v5.agree_deg, D84) of the pose, and that pose reaches the type's floor. Step 5: with
        locate's own tolerance (CHECK_AGREE_M + 1e-9): in moved:2 at 10 fps the search from the re-found rack's pose
        moved 5.0000000000000044 mm, and the rack failed on the rounding alone. Returns (ok, centre, yaw, check, moved)."""
        V = self.A
        c2, y2, ch2 = V.rack_refit(om, rt, r["centre"], r["yaw"])
        moved = math.hypot(c2[0] - r["centre"][0], c2[1] - r["centre"][1])
        turned = abs(math.degrees((y2 - r["yaw"] + math.pi / 2) % math.pi - math.pi / 2))
        ok = moved <= V.CHECK_AGREE_M + 1e-9 and turned <= V.agree_deg(rt.name) + 1e-6 and ch2["ratio2"] >= V.CHECK_FLOOR[rt.name]
        return ok, c2, y2, ch2, moved

    def _floor(self, rt):
        """The type's floor (v5) or v4's CHECK_MIN."""
        return self.A.CHECK_FLOOR[rt.name] if self.v5 else A.CHECK_MIN

    def _passes(self, rt, ch):
        """A pose's own check passes: v4's ratio (CHECK_MIN); v5: the type's floor (for a pose its search chose)."""
        return ch["ratio2"] >= (self.A.CHECK_FLOOR[rt.name] if self.v5 else A.CHECK_MIN)

    def _look_v5(self, frame, occl, depth):
        """v5's full look on the fused map of both cameras: agent_id_v5.locate (holders, the "agree" check, marks),
        then its proposals, classifier and fixed rules (as agent_id_v5.IdentificationAgent.look; a proposal the
        overhead camera's robot mask hides is "hidden", as the map's own rule). Returns (report, fused map)."""
        V = self.A
        self.agent = self._v5_ready if self._v5_ready is not None else self._v5_agent()
        om, _, _ = self._fused(depth, occl, frame.rgb)
        om, racks = V.locate(self._views(occl), om=om)
        props, _ = V.proposals(om, racks)
        self.agent._rack_types = [r["type"] for r in racks]
        keep, hidden = [], []
        for p in props:
            if p["kind"] == "slot":
                rt = V.RACK_TYPES[racks[p["rack"]]["type"]]
                rad, z0 = rt.pitch / 2, rt.base_t
            else:
                rad, z0 = float(p["feat"][2]) * 0.2 / 2 + 0.01, 0.0
            (hidden if V.hidden_by_mask(occl, self.calib, p["centre"], rad, z0, V.HIDDEN_TOP_M) else keep).append(p)
        self.agent.classify(keep)
        objects = []
        for p in keep:
            oop, why = V.judge(p, racks)
            if p["class"] == "none" and not oop:
                continue
            rec = {k: p[k] for k in ("kind", "centre", "class", "conf", "pose") if k in p}
            if p["kind"] == "slot":
                rec.update(rack=p["rack"], slot=p["slot"])
            objects.append({**rec, "out_of_place": oop, "reason": why})
        for p in hidden:
            rec = {"kind": p["kind"], "centre": p["centre"], "class": "hidden", "conf": 0.0, "out_of_place": False,
                   "reason": None}
            if p["kind"] == "slot":
                rec.update(rack=p["rack"], slot=p["slot"])
            objects.append(rec)
        return {"racks": racks, "objects": objects}, om

    def _initial(self, frame, occl, depth):
        t = frame.t_capture
        if self.v5:
            rep, om = self._look_v5(frame, occl, depth)
        else:
            self.model = "agent_id_model.pt (v4)"
            self.agent = A.IdentificationAgent(self.calib, net=self.net if self.net is not None else A.shared_net())
            look_depth = self._clean(depth)
            P = self.calib.points(look_depth).reshape(-1, 3).copy()
            P[occl.reshape(-1)] = np.nan
            if A.LEVEL:
                _, self.plane = A.level(P)
            with _ortho_class(SmoothOrtho if self.noisy else A.Ortho):
                rep = self.agent.look(frame.rgb, look_depth, robot_mask=occl)
        ev = []
        fine = [r for r in rep["racks"] if r["checked"] and not r["under_arm"]]
        if fine:            # step 3: each rack's bar estimate, the base a later shift is measured from
            if not self.v5:
                om, _, _ = self._local_ortho(depth, occl, frame.rgb, [self._rack_box(r) for r in fine],
                                             A.REFIT_SPAN_M + 0.01)
            for r in fine:
                self._set_bar_est(r, om)
        for r in rep["racks"]:
            r.update(present=True, last_seen_t=None if r["under_arm"] else t)
            self.racks.append(r)
            ev += self._mark_event(t, len(self.racks) - 1, first_seen=True)
        for k, r in enumerate(self.racks):
            if r["checked"]:
                rt = self.types[r["type"]]
                for i in range(rt.nx):
                    for j in range(rt.ny):
                        self.slots[(k, i, j)] = self._rec("none", 1.0)
        for o in rep["objects"]:
            if o["kind"] == "slot":       # a slot under the arm stays unknown: no reference there, found when seen
                self.slots[(o["rack"], *o["slot"])] = self._rec(None if o["class"] == "hidden" else o["class"],
                                                                o["conf"], o.get("pose"), o["out_of_place"], o["reason"])
            elif o["class"] != "hidden":
                self.free.append({"centre": o["centre"], **self._rec(o["class"], o["conf"], o.get("pose"),
                                                                    o["out_of_place"], o["reason"]), "last_seen_t": t})
            if o["out_of_place"]:
                if o["kind"] == "slot" and self.noisy and self.v5:     # step 5: held for a second look (below)
                    self.first_hold[(o["rack"], *o["slot"])] = {"rec": self.slots[(o["rack"], *o["slot"])], "n": 1}
                    continue
                where = (self._where(("slot", o["rack"], *o["slot"])) if o["kind"] == "slot"
                         else {"kind": "table", "centre": [round(c, 3) for c in o["centre"]]})
                ev.append(self._oop_event(t, where, o))
        self._build_areas()
        for key in self.first_hold:
            self._ask_first(key)
        hid = np.append(occl.ravel(), False)[self.apix].any(axis=1)
        for a, k in enumerate(self.akeys):
            self.astate[k].update(hidden_since=min(self.now0, t) if hid[a] else None,
                                  last_seen_t=None if hid[a] else t)
        self.ahidden = hid
        vis = self.watch & ~occl & np.isfinite(depth)
        self.ref[vis] = depth[vis]
        self.ref_far[vis] = np.where(np.isfinite(self.far), self.far, depth)[vis]
        self.prev[:] = depth
        self.initial_report = {k: rep[k] for k in ("notifications", "unchecked_racks", "timing_s") if k in rep}
        self.initial_report["racks"] = [     # step 4: each holder's check at the first look
            {**{k: r.get(k) for k in ("type", "centre", "yaw", "checked", "under_arm", "orientation")},
             "ratio2": r["check"]["ratio2"],
             "refit": {k: r["refit"][k] for k in ("moved_mm", "turned_deg", "accepted") if k in r["refit"]}
             if "refit" in r else None} for r in rep["racks"]]
        return ev

    def _ask_first(self, key):
        """Step 5: a held first-look slot alert asks a look at its slot K frames from now (a new window)."""
        a = self.aindex.get(("slot", *key))
        if a is not None:
            self.tent[("first", key)] = {"class": None, "low": False, "due": self.frames + self.K,
                                         "box": self._area_box(a), "asked": False}

    def _first_look_again(self, t, key, rec):
        """Step 5: a new look at a slot whose first-look alert is held. The same out-of-place reading again: the
        alert, now (FIRST_AGREE looks). Not out of place: the wait ends with no event, the slot as read now. Out of
        place but read otherwise: held again, its count kept (FIRST_AGREE + 1 looks, all out of place, alert)."""
        held = self.first_hold[key]
        self.tent.pop(("first", key), None)
        self.slots[key] = rec
        if not rec["out_of_place"]:
            del self.first_hold[key]
            return []
        old = held["rec"]
        same = old["class"] == rec["class"] and (old["conf"] < A.CONF_MIN) == (rec["conf"] < A.CONF_MIN)
        held["n"] += 1
        if (same and held["n"] >= FIRST_AGREE) or held["n"] > FIRST_AGREE:
            del self.first_hold[key]
            return [self._oop_event(t, self._where(("slot", *key)), rec)]
        held["rec"] = rec
        self._ask_first(key)
        return []

    @staticmethod
    def _rec(cls, conf, pose=None, oop=False, reason=None):
        return {"class": cls, "conf": float(conf), "pose": pose, "out_of_place": bool(oop), "reason": reason}

    def _mark_event(self, t, k, **extra):
        r = self.racks[k]
        where = {"kind": "rack", "rack": k, "type": r["type"], "centre": r["centre"]}
        m = r.get("mark", {})
        if r.get("orientation") == "read":
            return [_ev(t, "mark_read", where, status="ok", yaw_full=r["yaw_full"], flip=m.get("flip"), **extra)]
        return [_ev(t, "mark_read", where, status="unread", reason=m.get("reason"), checked=bool(r["checked"]),
                    **extra)]

    @staticmethod
    def _oop_event(t, where, rec):
        kind = "unidentified" if rec["conf"] < A.CONF_MIN else "out_of_place"
        return _ev(t, kind, where, cls=rec["class"], conf=round(float(rec["conf"]), 3), reason=rec["reason"],
                   pose=rec.get("pose"))

    # --- every frame -------------------------------------------------------------------------------------------------
    def update(self, frame):
        """One frame (oldest first). Returns the events it gave."""
        if frame.camera in self.extra:           # step 3: another camera says only which areas it sees clear
            cam = self.extra[frame.camera]
            t0, c0 = time.perf_counter(), time.process_time()
            with np.errstate(all="ignore"):
                cam["occl"] = self._occlusion(frame.joints, cam)
            if self.v5:
                cam["depth"], cam["rgb"] = frame.depth, frame.rgb
            cam["frames"] += 1
            self.times["extra"].append(time.perf_counter() - t0)
            self.times["extra_cpu"].append(time.process_time() - c0)
            return []
        if frame.camera != self.spec.name:
            return []
        t0, c0 = time.perf_counter(), time.process_time()
        with np.errstate(all="ignore"):
            occl = self._occlusion(frame.joints)
            t1 = time.perf_counter()
            if self.noisy:
                if self.win is None:
                    self.win = np.full((self.K, self.h, self.w), np.nan, np.float32)
                self.win[len(self.buf) % self.K if len(self.buf) < self.K else self.frames % self.K] = \
                    np.where(occl, np.nan, frame.depth)
                self.buf.append(None)                       # counts the frames in the window
                depth, self.far = np.fmin.reduce(self.win, axis=0), np.fmax.reduce(self.win, axis=0)
            else:
                self.buf.append(frame.depth)
                depth = self.far = frame.depth
            if self.agent is None and len(self.buf) < self.K:
                ev, tim = [], {"occlusion": t1 - t0, "waiting": 0.0}      # the first look waits for K frames
            elif self.agent is None:
                ev = self._initial(frame, occl, depth)
                tim = {"occlusion": t1 - t0, "initial": time.perf_counter() - t1}
                self.times["initial"] = round(tim["initial"], 3)
                self.times["initial_cpu"] = round(time.process_time() - c0, 3)
            else:
                ev, boxes, released = self._areas(frame.t_capture, occl)
                boxes += self.force_boxes
                self.force_boxes = []
                due = [b for f_, b in self.missing_looks if self.frames >= f_]      # step 5: a missing rack's place
                if due:
                    boxes += due
                    self.missing_looks = [(f_, b) for f_, b in self.missing_looks if self.frames < f_]
                for tk, w in list(self.tent.items()):     # second looks due
                    if tk[0] == "first" and (tk[1] not in self.first_hold or not self.racks[tk[1][0]]["present"]):
                        del self.tent[tk]                  # answered by the robot's transfer, or its rack gone or
                        self.first_hold.pop(tk[1], None)   # moved (the rack's own event then)
                        continue
                    if tk[0] == "first" and w["asked"] and self.frames >= w["due"] + self.K:
                        w.update(due=self.frames, asked=False)     # step 5: a held first look not answered: again
                    if not w["asked"] and self.frames >= w["due"]:
                        boxes.append(w["box"])
                        w["asked"] = True
                for k in list(self.recheck):        # racks undecided under the arm: checked once clear
                    r = self.racks[k]
                    if not r["present"]:
                        self.recheck.discard(k)
                    elif not self.A.rack_under_arm(occl, self.calib, self.types[r["type"]], r):
                        boxes.append(self._rack_box(r))
                        self.recheck.discard(k)
                t2 = time.perf_counter()
                regions = self._changes(depth, occl) + released
                t3, c3 = time.perf_counter(), time.process_time()
                first = []
                self._change_boxes = []
                for idx in regions:
                    b = self._region_box(idx, depth)
                    if b is not None:
                        boxes.append(b)
                        self._change_boxes.append(b)
                        if np.isnan(self.ref.ravel()[idx]).mean() >= FIRST_SEEN_SHARE:
                            first.append(b)
                    elif self.noisy:            # off the table or above it: nothing to judge; the reference holds it
                        self.ref.ravel()[idx] = np.fmin(self.ref.ravel()[idx], depth.ravel()[idx])
                        self.ref_far.ravel()[idx] = np.fmax(self.ref_far.ravel()[idx], self.far.ravel()[idx])
                        self._forget_lost(idx, depth)
                if boxes:
                    ev += self._reidentify(frame, depth, occl, boxes, regions, first)
                if self.shift_watch:
                    ev += self._confirm_shifts(frame, depth, occl)
                t4 = time.perf_counter()
                tim = {"occlusion": t1 - t0, "areas": t2 - t1, "changes": t3 - t2, "reidentify": t4 - t3}
                if boxes or self.shift_watch:
                    self.times["reidentify"].append(t4 - t3)
                    self.times["reidentify_cpu"].append(time.process_time() - c3)
            for r in self.free:
                a = self._tile_of(r["centre"])
                if a is not None and not self.ahidden[a]:
                    r["last_seen_t"] = frame.t_capture
        tim["total"] = time.perf_counter() - t0
        self.last_timing = {k: round(v, 4) for k, v in tim.items()}
        if self.agent is not None and "initial" not in tim:
            self.times["frame"].append(tim["total"])
            self.times["frame_cpu"].append(time.process_time() - c0)    # CPU of the process (all its threads)
        self.frames += 1
        self.t = frame.t_capture
        self._mark_hidden_window(ev, frame.t_capture)
        for e in ev:
            e["detail"].update(t_capture=e["t"], seq=frame.seq)
            e["t"] = round(float(frame.t_ready), 4)
        self.events += ev
        return ev

    def _mark_hidden_window(self, ev, t):
        """D82: a change judged within REVEAL_WINDOW_S of its area being seen again, after being hidden REVEAL_MIN_S
        or more, happened while it was hidden: its detail gains changed_while_hidden, the times it was last seen
        before and first seen again (by either camera)."""
        for e in ev:
            if e["kind"] not in ("object_new", "object_gone", "out_of_place", "unidentified"):
                continue
            w = e["where"]
            if w.get("kind") == "slot":
                a = self.aindex.get(("slot", w["rack"], *w["slot"]))
            elif w.get("kind") == "table":
                a = self._tile_of(w["centre"])
            else:
                continue
            rv = None if a is None else self.astate[self.akeys[a]].get("reveal")
            if (rv and t - rv["seen_again"] <= REVEAL_WINDOW_S
                    and (rv["hidden_s"] is None or rv["hidden_s"] >= REVEAL_MIN_S)):
                e["detail"]["changed_while_hidden"] = {"seen_before": None if rv["seen_before"] is None
                                                       else round(rv["seen_before"], 4),
                                                       "seen_again": round(rv["seen_again"], 4)}

    def _match_slot(self, xy):
        """The slot of a checked rack nearest xy, within half a pitch: (distance, (rack, i, j)), or None."""
        best = None
        for k, r in enumerate(self.racks):
            if not (r["present"] and r["checked"]):
                continue
            rt = self.types[r["type"]]
            for (i, j), c in A.slot_centres(rt, r["centre"], r.get("yaw_full", r["yaw"])).items():
                dd = float(np.hypot(*(c - xy)))
                if dd <= rt.pitch / 2 and (best is None or dd < best[0]):
                    best = (dd, (k, int(i), int(j)))
        return best

    def robot_event(self, ev):
        """D82: the controller's own transfer (its knowledge, not the simulator's): kind "pick" (it took an object of
        class cls from the slot at xy) or "place" (it set one down there), at time t. The map's memory of that slot
        changes at once, without a look and without an event: when the slot is seen again, a look that agrees gives
        nothing, one that does not gives the usual event. A pick or place the map cannot match to a slot (within half
        a pitch of a slot of a checked rack) is only recorded. Kind "target": the transfer commanded now (its slots'
        xy in "xys", in order): the pinch on it is the controller's own move, not an unexplained entry; its slots
        are needed by the job."""
        if ev["kind"] == "target":
            xys = [np.asarray(q, float) for q in ev["xys"]]
            rec = {"t": round(float(ev["t"]), 4), "kind": "target",
                   "xys": [[round(float(v), 4) for v in q] for q in xys], "slots": []}
            self.robot_route = np.array(xys)
            self.robot_target = set()
            for q in xys:
                best = self._match_slot(q)
                rec["slots"].append(None if best is None else list(best[1]))
                if best is not None:
                    self.robot_target.add(("slot", *best[1]))
                    self.needed.add(("slot", *best[1]))
                else:                    # no known slot there (its holder never seen): the table tile under it
                    a = self._tile_of(q)
                    if a is not None:
                        self.needed.add(self.akeys[a])
                    # step 6: the controller works at a slot of a holder the map does not hold: a look there (its
                    # holder found anew; T046 moved_18, removed_12: r50_src missing from the first look)
                    self.force_boxes.append((q[0] - TARGET_LOOK_M, q[1] - TARGET_LOOK_M,
                                             q[0] + TARGET_LOOK_M, q[1] + TARGET_LOOK_M))
            self.robot_log.append(rec)
            return
        xy = np.asarray(ev["xy"], float)
        best = self._match_slot(xy)
        rec = {"t": round(float(ev["t"]), 4), "kind": ev["kind"], "xy": [round(float(v), 4) for v in xy],
               "cls": ev.get("cls"), "slot": None}
        if best is not None:
            key = best[1]
            self.slots[key] = (self._rec("none", 1.0) if ev["kind"] == "pick"
                               else self._rec(ev.get("cls"), 1.0, "standing"))
            self.slots[key]["robot_t"] = rec["t"]
            for tk in (("slot", key), ("blocked", key), ("first", key)):
                self.tent.pop(tk, None)
            self.blocked.pop(key, None)
            self.first_hold.pop(key, None)       # step 5: the controller's own transfer answers it
            st = self.astate.get(("slot", *key))
            if st is not None:
                st["explained_t"] = rec["t"]
            rec["slot"] = [key[0], key[1], key[2]]
            rec["off_mm"] = round(best[0] * 1000, 2)
        else:
            self.robot_unmatched.append(rec)
        self.robot_log.append(rec)

    def _match_late(self, t):
        """Step 6: a pick or place the map could not match (its holder not yet held) is matched once its holder is
        found, within LATE_MATCH_S: the record gains its slot and "late_t". The slot takes the transfer's result
        only while the map has no reading of it (class None); a look since then is newer than the transfer."""
        keep = []
        for rec in self.robot_unmatched:
            if t - rec["t"] > LATE_MATCH_S:
                continue
            best = self._match_slot(np.asarray(rec["xy"], float))
            if best is None:
                keep.append(rec)
                continue
            key = best[1]
            if self.slots.get(key, {}).get("class") is None:
                self.slots[key] = (self._rec("none", 1.0) if rec["kind"] == "pick"
                                   else self._rec(rec.get("cls"), 1.0, "standing"))
                self.slots[key]["robot_t"] = rec["t"]
            rec.update(slot=[key[0], key[1], key[2]], off_mm=round(best[0] * 1000, 2), late_t=round(float(t), 4))
        self.robot_unmatched = keep

    def _tile_of(self, xy):
        n = int(round(2 * A.HALF / TILE_M))
        ti, tj = int((xy[0] + A.HALF) // TILE_M), int((xy[1] + A.HALF) // TILE_M)
        return self.aindex.get(("tile", ti, tj)) if 0 <= ti < n and 0 <= tj < n else None

    def _changes(self, depth, occl):
        """Pixels whose depth differs from the reference, outside the occlusion and the held pixels; how many frames
        each change has held; the regions in which it has held n_settle frames. Returns each region's flat
        pixel indices."""
        vis = self.watch & ~occl & ~self.hold & np.isfinite(depth)
        thr = change_threshold(depth, self.spec.noise)
        if self.noisy:      # nearer than the reference, or farther than anything its window showed; or lost: a pixel
            # with a reading in the reference and none in any of the K frames (a clear shell now covers it)
            lost = self.watch & ~occl & ~self.hold & np.isnan(depth) & np.isfinite(self.ref)
            cand = (vis & ((depth < self.ref - thr) | (depth > self.ref_far + thr) | np.isnan(self.ref))) | lost
            same = (np.abs(depth - self.prev) <= thr) | (lost & self.prev_lost)
            self.prev_lost = lost
        else:
            cand = vis & ~(np.abs(depth - self.ref) <= thr)    # a NaN reference (never seen) is a change
            same = np.abs(depth - self.prev) <= thr
        self.count = np.where(cand, np.where(same, np.minimum(self.count + 1, 1000), 1), 0).astype(np.int16)
        self.age = np.where(cand, np.minimum(self.age + 1, 1000), 0).astype(np.int16)
        self.prev = np.where(np.isfinite(depth), depth, self.prev)
        if not cand.any():
            return []
        hb, wb = self.h // BLOCK, self.w // BLOCK

        def blocks(x):      # changed pixels per BLOCK x BLOCK block (at most 16: uint8 holds it)
            u = x.view(np.uint8).reshape(hb, BLOCK, self.w).sum(axis=1, dtype=np.uint8)
            return u.reshape(hb, wb, BLOCK).sum(axis=2, dtype=np.uint8)
        if self.noisy:      # shares, so that scattered outliers do not make a change
            nc = blocks(cand)
            cb = nc >= BLOCK_SHARE * BLOCK * BLOCK
            ub = blocks(cand & (self.count < self.n_settle)) > 0.5 * nc
            ob = blocks(cand & (self.age >= self.n_moving)) >= 0.5 * np.maximum(nc, 1)
        else:
            cb = blocks(cand) > 0
            ub = blocks(cand & (self.count < self.n_settle)) > 0
            ob = blocks(cand & (self.age >= self.n_moving)) > 0
        lab, _ = ndimage.label(cb, structure=np.ones((3, 3)))
        out = []
        for k, sl in enumerate(ndimage.find_objects(lab), 1):
            comp = lab[sl] == k
            nb = int(comp.sum())
            if nb < MIN_BLOCKS or ((comp & ub[sl]).sum() > UNSETTLED_MAX * nb
                                   and (comp & ob[sl]).sum() < MOVING_SHARE * nb):
                continue
            r0, c0 = sl[0].start * BLOCK, sl[1].start * BLOCK
            sub = (np.repeat(np.repeat(comp, BLOCK, axis=0), BLOCK, axis=1)
                   & cand[r0:sl[0].stop * BLOCK, c0:sl[1].stop * BLOCK])
            rr, cc = np.nonzero(sub)
            idx = (rr + r0) * self.w + (cc + c0)
            if self.noisy and nb < MIN_BLOCKS_NOISY and len(idx) < MIN_PIXELS_NOISY:
                continue
            out.append(idx)
        return out

    def _region_box(self, idx, depth):
        """The table box (x0, y0, x1, y1) of a change: its pixels at the new depth and at the reference depth."""
        pts = []
        for d in (depth.ravel()[idx], self.ref.ravel()[idx]):
            ok = np.isfinite(d)
            if ok.any():
                pts.append(self._points(idx[ok], d[ok]))
        if not pts:
            return None
        P = np.concatenate(pts)
        P = P[(np.abs(P[:, 0]) < A.HALF) & (np.abs(P[:, 1]) < A.HALF) & (P[:, 2] < A.ROBOT_ABOVE_M)]
        if not len(P):
            return None
        return (float(P[:, 0].min()), float(P[:, 1].min()), float(P[:, 0].max()), float(P[:, 1].max()))

    # --- on a change: identify the changed area only ----------------------------------------------------------------
    def _reidentify(self, frame, depth, occl, boxes, regions, first):
        t = frame.t_capture
        ev = []
        self._evid = self._evidence_points(depth, regions) if self.noisy else None

        def near(xy, grow, bxs=boxes):
            return any(b[0] - grow <= xy[0] <= b[2] + grow and b[1] - grow <= xy[1] <= b[3] + grow for b in bxs)

        def overlaps(r):
            x0, y0, x1, y1 = self._rack_box(r, 0.01)
            return any(not (b[2] < x0 or x1 < b[0] or b[3] < y0 or y1 < b[1]) for b in boxes)
        touched = [k for k, r in enumerate(self.racks) if r["present"] and overlaps(r)]
        # the ortho map: every point within REGION_GROW_M of a change or of a rack it touches (its whole footprint)
        om, Psel, col = self._local_ortho(depth, occl, frame.rgb,
                                          list(boxes) + [self._rack_box(self.racks[k]) for k in touched], REGION_GROW_M)
        rebuilt, moved, defer = False, [], set()
        # 1. the racks the change touches: still where they were?
        for k in touched:
            r = self.racks[k]
            rt = self.types[r["type"]]
            ch = self.A.rack_check(om, rt, r["centre"], r["yaw"])
            under = self.A.rack_under_arm(occl, self.calib, rt, r)
            # at its pose, as it was (v5 too: its ratio with its own band). v5: only a rack already checked; one never
            # checked must pass "agree" (below). An empty rack one pitch off reaches CHECK_MIN, its bars on the true
            # bars but one border (T033 step 4 rerun with v5a: r50_dst 50 mm off, checked, in 4 of 18 jobs)
            if ch["ratio2"] >= self.A.CHECK_MIN and (r["checked"] or not self.v5):
                r["check"] = ch
                r.pop("cover_under", None)
                self.tent.pop(("rack", k), None)
                if not under:
                    r["last_seen_t"] = t
                    # the changes themselves, not the re-looks the map asks for (the re-look that ends a shift
                    # watch covers the whole rack: it started a new watch, and the rack's slots went unjudged)
                    if k not in self.shift_watch and self._cover(r, self._change_boxes) >= (
                            SHIFT_COVER_NOISY if self.noisy else SHIFT_COVER):
                        self.shift_watch[k] = {"est": [], "tries": 0,     # confirmed over the next frames (a noisy
                                               "start": self.frames + self.K - 1}   # camera's: once its window is new)
                if not r["checked"]:
                    r["checked"] = rebuilt = True
                    ev += self._read_mark(t, k, Psel, col, occl, om)
                if "bar_est" not in r and not under:
                    self._set_bar_est(r, om)
                continue
            if under:
                self.recheck.add(k)     # partly hidden: no decision now (the hidden part gives no evidence;
                cover = self._cover(r, self._change_boxes)      # agent_id's rule); checked again as soon as clear
                if (self.noisy and r["checked"] and cover >= MOVE_COVER_NOISY
                        and ch["ratio2"] < self._floor(rt)):
                    # step 6: a rack changed all over and failing well below its floor while the arm hides part of
                    # it: the change is absorbed into the reference now, so the cover it showed is kept for the
                    # decision when it is clear, and its slots wait for that decision (T046 moved_10: r15_dst taken
                    # away while the arm worked there; clear of the arm the change was gone, and 12 slots "emptied")
                    r["cover_under"] = max(r.get("cover_under", 0.0), cover)
                    defer.add(k)
                continue
            cover_under = r.pop("cover_under", 0.0)
            old = {"centre": r["centre"], "yaw": r["yaw"], "yaw_full": r.get("yaw_full")}
            kept = r.get("noise_kept")
            if (self.noisy and r["checked"] and kept is not None and self.frames - kept[0] < self.n_keep
                    and ch["ratio2"] >= kept[1] - 0.03):
                continue                 # judged noise a moment ago, and no worse now: no second search
            if self.v5:     # v5's check: the search returns to the pose ("agree")
                agree, c2, y2, ch2, _ = self._agree(om, rt, r)
            else:
                c2, y2, ch2 = self.A.rack_refit(om, rt, r["centre"], r["yaw"])
                agree = (self.noisy and ch["ratio2"] >= NOISY_KEEP_MIN
                         and math.hypot(c2[0] - r["centre"][0], c2[1] - r["centre"][1]) <= NOISY_KEEP_M)
            if r["checked"] and agree:
                r["check"] = ch          # noise, not a move: the best pose nearby is within NOISY_KEEP_M of it
                r["noise_kept"] = (self.frames, ch["ratio2"])
                continue
            if not r["checked"]:         # a rack never checked: it fails again (nothing new), or passes now near
                late = agree if self.v5 else (       # where it was found: checked late, not moved (a noisy camera:
                    ch2["ratio2"] >= A.CHECK_MIN and (not self.noisy or math.hypot(   # within LATE_MAX_M)
                        c2[0] - r["centre"][0], c2[1] - r["centre"][1]) <= LATE_MAX_M))
                if self.v5 and not late:     # v5: found anew there (as its locate does at every look): the finder's
                    for f in self.A.find_racks(Psel, {r["type"]: rt}):     # pose may have been off at the first
                        if math.hypot(f["centre"][0] - r["centre"][0], f["centre"][1] - r["centre"][1]) <= max(
                                REFIND_M, rt.pitch + 0.01):     # the first look's pose may be a pitch off
                            ok, c3, y3, ch3, _ = self._agree(om, rt, f)
                            if ok:
                                late, c2, y2, ch2 = True, c3, y3, ch3
                                break
                if late:
                    r.update(centre=c2, yaw=y2, check=ch2, checked=True, last_seen_t=t)
                    self._set_bar_est(r, om)
                    ev += self._read_mark(t, k, Psel, col, occl, om)
                    rebuilt = True
                else:
                    r["check"] = ch
                continue
            if (self.noisy and ("rack", k) not in self.tent
                    and max(self._cover(r, self._change_boxes), cover_under) < MOVE_COVER_NOISY):
                r["check"] = ch          # a noisy camera: the rack's box hardly changed, so it has not moved (a full
                continue                 # 15 mL rack of clear tubes refits 15 mm off, two looks agreeing)
            passes = self._passes(rt, ch2)
            if self.noisy and not passes and self._fresh_new(k, t):
                self.tent.pop(("rack", k), None)     # gone, and a rack of its type was just found anew elsewhere: its
            elif self.noisy and self._rack_unconfirmed(k, "near" if passes else "gone", c2):   # window is the second look
                continue                 # a noisy camera: a rack moves only when a second look agrees
            if passes:
                r.update(centre=c2, yaw=y2, check=ch2, checked=True, last_seen_t=t)
                self._set_bar_est(r, om)
                self._fine_yaw(r, om)
                ev.append(_ev(t, "rack_moved", {"kind": "rack", "rack": k, "type": r["type"]}, found="near",
                              **{"from": old, "to": {"centre": c2, "yaw": r["yaw"]}}))
                ev += self._read_mark(t, k, Psel, col, occl, om)
                moved.append(k)
            else:
                r.update(present=False, check=ch)
                r["lost_slots"] = {key[1:]: v for key, v in self.slots.items() if key[0] == k}
                for key in [s for s in self.slots if s[0] == k]:
                    del self.slots[key]
                new = self._fresh_new(k, t)
                if new:          # seen at its new place first (found anew a moment ago): it has moved there
                    j = max(new, key=lambda j: self.racks[j]["new_t"])
                    self.racks[j]["moved_from_t"] = t
                    ev.append(_ev(t, "rack_moved", {"kind": "rack", "rack": j, "type": r["type"]}, found="elsewhere",
                                  linked=k, **{"from": old, "to": {"centre": self.racks[j]["centre"],
                                                                   "yaw": self.racks[j]["yaw"]}}))
                else:
                    ev.append(_ev(t, "rack_moved", {"kind": "rack", "rack": k, "type": r["type"]}, found="not here",
                                  **{"from": old, "to": None}))
                    for b in dict.fromkeys(b_ for _, b_ in self.recent_big):   # step 5: look again where a rack may
                        self.missing_looks += [(self.frames + n * self.K, b) for n in range(MISSING_LOOKS)]   # be now
            self.shift_watch.pop(k, None)
            rebuilt = True
        # 2. racks the map does not hold: a moved rack's new place, a new rack, or one never seen before
        area_min = FIND_MIN_SHARE * min(rt_.size_xy[0] * rt_.size_xy[1] for rt_ in self.types.values())
        self.recent_big = [(t_, b) for t_, b in self.recent_big if t - t_ <= MOVE_LINK_S] + [
            (t, b) for b in self._change_boxes if (b[2] - b[0]) * (b[3] - b[1]) >= area_min
            and self._in_rack(((b[0] + b[2]) / 2, (b[1] + b[3]) / 2), 0.02) is None]
        if any(not r["present"] for r in self.racks) or any(
                (x1 - x0) * (y1 - y0) >= area_min and self._in_rack(((x0 + x1) / 2, (y0 + y1) / 2), 0.02) is None
                for x0, y0, x1, y1 in boxes):
            for f in self.A.find_racks(Psel, self.types):
                if self._in_rack(f["centre"], -0.01) is not None or not near(f["centre"], 0.0):
                    continue
                rt = self.types[f["type"]]
                f["check"] = self.A.rack_check(om, rt, f["centre"], f["yaw"])
                f["under_arm"] = self.A.rack_under_arm(occl, self.calib, rt, f)
                if self.v5:         # v5 (locate): under the arm its own check's floor; clear of it, "agree"
                    if f["under_arm"]:
                        ok = self._passes(rt, f["check"])
                    else:
                        ok, c2, y2, ch2, mv = self._agree(om, rt, f)
                        if not ok and mv <= SECOND_MAX_M + 1e-9 and self._passes(rt, ch2):
                            # step 6: one more search, from the searched pose; taken only if it returns within
                            # CHECK_AGREE_M (and the type's turn) of it. Development moved:17: the finder's pose 8
                            # and 6 mm off while the window still held the move, the searched pose 3 mm from the truth
                            ok, c3, y3, ch3, _ = self._agree(om, rt, {"centre": c2, "yaw": y2})
                            if ok:
                                c2, y2, ch2 = c3, y3, ch3
                                f["second_search"] = round(float(mv), 4)
                        if ok:
                            f.update(centre=c2, yaw=y2, check=ch2)
                    if not ok:
                        continue
                else:
                    if f["check"]["ratio2"] < A.CHECK_MIN and not f["under_arm"]:
                        c2, y2, ch2 = self.A.rack_refit(om, rt, f["centre"], f["yaw"])
                        if ch2["ratio2"] >= A.CHECK_MIN:
                            f.update(centre=c2, yaw=y2, check=ch2)
                    if f["check"]["ratio2"] < A.CHECK_MIN:
                        continue    # not a rack the check confirms: its area stays with the table
                f.update(checked=True, present=True, last_seen_t=t)
                self._set_bar_est(f, om)
                lost = [k for k, r in enumerate(self.racks) if not r["present"] and r["type"] == f["type"]]
                if not lost and self.noisy:     # a rack of the type waiting for a second look as gone or moved:
                    for k, r in enumerate(self.racks):      # found here, it has moved here
                        tw = self.tent.get(("rack", k))
                        if r["present"] and r["type"] == f["type"] and tw is not None:
                            del self.tent[("rack", k)]
                            r["present"] = False
                            r["lost_slots"] = {key[1:]: v for key, v in self.slots.items() if key[0] == k}
                            for key in [s_ for s_ in self.slots if s_[0] == k]:
                                del self.slots[key]
                            lost = [k]
                            break
                if lost or not near(f["centre"], 0.0, first):
                    self._fine_yaw(f, om)        # step 6: a moved rack (or one found anew): its turn from the bars
                if lost:
                    k = lost[0]
                    old = {"centre": self.racks[k]["centre"], "yaw": self.racks[k]["yaw"]}
                    self.racks[k].update(f)
                    for key, v in self.racks[k].pop("lost_slots", {}).items():    # its contents as they were: the
                        self.slots[(k, *key)] = v                                  # new look reports differences
                    moved.append(k)
                    ev.append(_ev(t, "rack_moved", {"kind": "rack", "rack": k, "type": f["type"]}, found="elsewhere",
                                  **{"from": old, "to": {"centre": f["centre"], "yaw": f["yaw"]}}))
                else:
                    fs = near(f["centre"], 0.0, first)
                    if not fs:
                        f["new_t"] = t       # a rack appeared where the map saw the table: maybe a moved one
                    self.racks.append(f)
                    k = len(self.racks) - 1
                    ev.append(_ev(t, "object_new", {"kind": "rack", "rack": k, "type": f["type"]},
                                  centre=f["centre"], yaw=f["yaw"], first_seen=fs))
                ev += self._read_mark(t, k, Psel, col, occl, om, first_seen=not lost)
                rebuilt = True
        if rebuilt:
            self._build_areas()
            for k, r in enumerate(self.racks):
                if r["present"] and r["checked"] and not any(s[0] == k for s in self.slots):
                    rt = self.types[r["type"]]
                    for i in range(rt.nx):
                        for j in range(rt.ny):
                            self.slots[(k, i, j)] = self._rec(None, 0.0)
                    boxes.append(self._rack_box(r))
            for k in moved:
                boxes.append(self._rack_box(self.racks[k]))
            if self.robot_unmatched:
                self._match_late(t)
        # 3. the slots and the table in the change: the agent's proposals, classifier and fixed rules
        live = [k for k, r in enumerate(self.racks) if r["present"]]
        racks = [self.racks[k] for k in live]
        props, _ = self.A.proposals(om, racks)
        chosen, waiting = [], []
        for p in props:
            if p["kind"] == "slot":
                if live[p["rack"]] in self.shift_watch or live[p["rack"]] in defer:
                    continue        # its pose is being confirmed (or decided once clear of the arm): its slots are
                                    # identified once that is done
                rt = self.types[racks[p["rack"]]["type"]]
                if not near(p["centre"], rt.pitch / 2 + SLOT_PICK_M):
                    continue
                rad, z0 = rt.pitch / 2, rt.base_t
                where = self._where(("slot", live[p["rack"]], *p["slot"]))
            else:
                if not near(p["centre"], FREE_KEEP_M):
                    continue
                rad, z0 = float(p["feat"][2]) * 0.2 / 2 + 0.01, 0.0
                where = {"kind": "table", "centre": [round(c, 3) for c in p["centre"]]}
            if self.A.hidden_by_mask(occl, self.calib, p["centre"], rad, z0, A.HIDDEN_TOP_M):
                if any(math.hypot(p["centre"][0] - w["centre"][0], p["centre"][1] - w["centre"][1]) < w["rad"]
                       for w in self.pending):
                    continue        # already waiting
                waiting.append({"where": where, "centre": [float(c) for c in p["centre"]], "rad": rad, "z0": z0,
                                "since": t, "alerted": False})
            else:
                chosen.append(p)
        self.agent._rack_types = [r["type"] for r in racks]
        self.agent.classify(chosen)
        found = []
        for p in chosen:
            oop, why = self.A.judge(p, racks)
            rec = self._rec(p["class"], p["conf"], p.get("pose"), oop, why)
            if p["kind"] == "slot":
                key = (live[p["rack"]], *p["slot"])
                self.looks[key] = self.looks.get(key, 0) + 1
                if key in self.first_hold:      # step 5: its first-look alert waits for this look
                    ev += self._first_look_again(t, key, rec)
                    continue
                sbox = self._area_box(self.aindex[("slot", *key)]) if ("slot", *key) in self.aindex else None
                if self.slots.get(key, {}).get("class") == rec["class"]:      # agrees with the map again
                    if self.blocked.pop(key, None) is not None:
                        self.flicker[key] = self.frames
                    self.tent.pop(("blocked", key), None)
                rad_ = self.types[racks[p["rack"]]["type"]].pitch / 2
                evident = self._evident(self.slots.get(key), rec, p["centre"], rad_)
                shown = self._shown(self.slots.get(key), rec, p["centre"], rad_)
                if self.looks[key] > 2 and not evident:
                    # a noisy camera: the class would change with no depth change in the slot (the first two looks
                    # at a slot are not gated; two looks then decide). Taken only when BLOCKED_AGREE looks, K
                    # frames apart, all give it (a change the reference absorbed while the arm worked there)
                    if not self._persistent(key, rec, sbox):
                        continue
                elif self.noisy and not shown and self._unconfirmed(("slot", key), rec, self.slots.get(key),
                                                     sbox):
                    continue
                ev += self._slot_change(t, key, rec)
                self.slots[key] = rec
            elif p["class"] != "none" or oop:
                found.append({"centre": [float(c) for c in p["centre"]], **rec, "last_seen_t": t})
        ev += self._free_change(t, found, near, occl, waiting)
        # 4. the change is judged and becomes the reference, except where an object waits for a clear view. A noisy
        # camera whose change left the map as it was (no event, nothing waiting for a second look) widens the
        # reference to hold both readings: clear plastic that flickers then stops making changes
        widen = self.noisy
        for idx in regions:
            wait = np.zeros(len(idx), bool)
            if waiting:
                d = depth.ravel()[idx]
                d = np.where(np.isfinite(d), d, self.ref.ravel()[idx])      # a lost pixel: where the reference saw
                ok = np.isfinite(d)
                xy = np.full((len(idx), 2), np.inf)
                xy[ok] = self._points(idx[ok], d[ok])[:, :2]
                for wp in waiting:
                    hit = np.hypot(xy[:, 0] - wp["centre"][0], xy[:, 1] - wp["centre"][1]) <= wp["rad"] + PENDING_GROW_M
                    wp.setdefault("idx", [])
                    wp["idx"].append(idx[hit & ~wait])
                    wait |= hit
            done = idx[~wait]
            far = np.where(np.isfinite(self.far), self.far, depth).ravel()[done]
            if widen:
                self.ref.ravel()[done] = np.fmin(self.ref.ravel()[done], depth.ravel()[done])
                self.ref_far.ravel()[done] = np.fmax(self.ref_far.ravel()[done], far)
            else:
                self.ref.ravel()[done] = depth.ravel()[done]
                self.ref_far.ravel()[done] = far
            if self.noisy:
                self._forget_lost(done, depth)
            self.count.ravel()[done] = 0
            self.age.ravel()[done] = 0
        for wp in waiting:
            wp["idx"] = np.concatenate(wp.get("idx", [np.zeros(0, np.int64)]))
            self.hold.ravel()[wp["idx"]] = True
            self.pending.append(wp)
        if self.noisy:          # where the map changed, the reference is the present window again (a removal later
            self._reset_ref([self._event_box(e) for e in ev], depth, occl)     # must show as farther than it)
        return ev

    def _evidence_points(self, depth, regions):
        """Step 3: the table points (x, y) of the changed pixels by kind: "appear" (nearer than the reference, a
        reading lost, or a reading where the reference had none) and "vanish" (farther than the reference's window,
        or a reading where it had none). Placed at the new depth, or the reference's for a lost reading."""
        if not regions:
            return {"appear": np.zeros((0, 2)), "vanish": np.zeros((0, 2))}
        idx = np.concatenate(regions)
        d, r, rf = self._clean(depth).ravel()[idx], self.ref.ravel()[idx], self.ref_far.ravel()[idx]
        thr = change_threshold(d, self.spec.noise)
        fin, rfin = np.isfinite(d), np.isfinite(r)
        lost = np.isnan(depth.ravel()[idx]) & rfin       # no reading at all (a mixed reading removed is not lost)
        new = fin & ~rfin
        kinds = {"appear": (fin & rfin & (d < r - thr)) | lost | new,
                 "vanish": (fin & np.isfinite(rf) & (d > rf + thr)) | new}
        loc = np.where(fin, d, r)
        out = {}
        for k, m in kinds.items():
            ok = m & np.isfinite(loc)
            out[k] = self._points(idx[ok], loc[ok])[:, :2] if ok.any() else np.zeros((0, 2))
        return out

    def _count_evidence(self, kind, centre, rad):
        if self._evid is None:
            return 1 << 30
        P = self._evid[kind]
        return int((np.hypot(P[:, 0] - centre[0], P[:, 1] - centre[1]) <= rad).sum()) if len(P) else 0

    def _evident(self, old, rec, centre, rad):
        """Whether a slot's class may change: always for an ideal camera, a slot not identified yet, or no change; for
        a noisy camera, an object appearing needs EVID_MIN "appear" pixels within the slot, one leaving EVID_MIN
        "vanish" pixels, one becoming another either."""
        if self._evid is None or old is None or old["class"] is None:
            return True
        was, now = old["class"], rec["class"]
        if was == now and (old.get("conf", 0.0) >= A.CONF_MIN) == (rec["conf"] >= A.CONF_MIN):
            return True
        a = self._count_evidence("appear", centre, rad)
        v = self._count_evidence("vanish", centre, rad)
        if was == "none":
            return a >= EVID_MIN
        if now == "none":
            return v >= EVID_MIN
        return max(a, v) >= EVID_MIN

    def _shown(self, old, rec, centre, rad):
        """A noisy camera: the slot's class changes and the depth shows it (EVID_MIN pixels of the right kind): no
        second look is needed then."""
        if self._evid is None or old is None or old["class"] is None or old["class"] == rec["class"]:
            return False
        return self._evident(old, rec, centre, rad)

    def _forget_lost(self, idx, depth):
        """A judged pixel with no reading in its window has none in the reference either (it stops being lost)."""
        gone = idx[np.isnan(depth.ravel()[idx])]
        self.ref.ravel()[gone] = np.nan
        self.ref_far.ravel()[gone] = np.nan

    def _event_box(self, e):
        w = e["where"]
        if e["kind"] in ("object_new", "object_gone", "out_of_place", "unidentified") and "centre" in w:
            r = (self.types[w["type"]].pitch / 2 if w["kind"] == "slot" else FREE_MATCH_M) + 0.01
            return (w["centre"][0] - r, w["centre"][1] - r, w["centre"][0] + r, w["centre"][1] + r)
        return None

    def _reset_ref(self, boxes, depth, occl):
        boxes = [b for b in boxes if b is not None]
        if not boxes:
            return
        idx = np.flatnonzero(self.watch & ~occl & np.isfinite(depth))
        P = self._points(idx, depth.ravel()[idx])
        hit = np.zeros(len(idx), bool)
        for x0, y0, x1, y1 in boxes:
            hit |= (P[:, 0] >= x0) & (P[:, 0] <= x1) & (P[:, 1] >= y0) & (P[:, 1] <= y1)
        idx = idx[hit]
        self.ref.ravel()[idx] = depth.ravel()[idx]
        # the farthest reading too is the present one: the window may still hold frames from before the change
        # (a box put 0.1 s earlier had the table as its farthest reading, so taking it away later showed nothing)
        self.ref_far.ravel()[idx] = depth.ravel()[idx]

    def _local_ortho(self, depth, occl, rgb, boxes, grow):
        """The ortho map (agent_id.Ortho) of the visible points within grow of the boxes, heights from the table plane;
        and those points below agent_id.ROBOT_ABOVE_M with their colours (the rack finder's and mark reader's input).
        v5: its fused map of both cameras and its cells (_fused)."""
        if self.v5:
            return self._fused(depth, occl, rgb, boxes, grow)
        if self.noisy:        # only the image part that can hold the boxes (their corners up to the robot's height)
            X = np.array([(x, y, z) for x0, y0, x1, y1 in boxes for x in (x0 - grow, x1 + grow)
                          for y in (y0 - grow, y1 + grow) for z in (0.0, A.ROBOT_ABOVE_M)])
            c = (X - self.calib.pos) @ self.calib.rot
            u = self.calib.cx + self.calib.f * c[:, 0] / -c[:, 2]
            v = self.calib.cy - self.calib.f * c[:, 1] / -c[:, 2]
            u0, u1 = int(max(0, u.min() - 4)), int(min(self.w, u.max() + 5))
            v0, v1 = int(max(0, v.min() - 4)), int(min(self.h, v.max() + 5))
            P = np.full((self.h, self.w, 3), np.nan)
            if u1 > u0 and v1 > v0:
                d = self._clean(depth[v0:v1, u0:u1])
                rx, ry = self.calib._rx[v0:v1, u0:u1], self.calib._ry[v0:v1, u0:u1]
                P[v0:v1, u0:u1] = np.stack([rx * d, ry * d, -d], axis=-1) @ self.calib.rot.T + self.calib.pos
            P = P.reshape(-1, 3)
        else:
            P = self.calib.points(depth).reshape(-1, 3).copy()
        P[occl.reshape(-1)] = np.nan
        a, b, c0 = self.plane
        P[:, 2] -= a * P[:, 0] + b * P[:, 1] + c0
        keep = np.zeros(len(P), bool)
        for x0, y0, x1, y1 in boxes:
            keep |= (P[:, 0] >= x0 - grow) & (P[:, 0] <= x1 + grow) & (P[:, 1] >= y0 - grow) & (P[:, 1] <= y1 + grow)
        P[~keep] = np.nan
        sel = np.isfinite(P[:, 2]) & (P[:, 2] < A.ROBOT_ABOVE_M)
        return (SmoothOrtho if self.noisy else A.Ortho)(P, rgb), P[sel], rgb.reshape(-1, 3)[sel]

    def _clean(self, depth):
        """Step 3: a noisy camera's depth for identification, without its mixed readings (a pixel between the two
        sides of a depth step, FLY_STEP_M and FLY_GAP_M). An ideal camera's depth as it is."""
        if not self.noisy:
            return depth
        fin = np.isfinite(depth)
        hi = ndimage.maximum_filter(np.where(fin, depth, -np.inf), 3)
        lo = ndimage.minimum_filter(np.where(fin, depth, np.inf), 3)
        mixed = (hi - lo > FLY_STEP_M) & (depth - lo > FLY_GAP_M) & (hi - depth > FLY_GAP_M)
        return np.where(mixed, np.nan, depth).astype(np.float32)

    def _set_bar_est(self, r, om):
        c, y = self._fine_pose(om, self.types[r["type"]], r["centre"], r["yaw"])
        r["bar_est"] = (c, y)

    def _fine_yaw(self, r, om):
        """Step 6: a rack placed anew (moved, or found anew after the first look) takes its bar estimate's turn
        (_fine_pose) when that lies within FINE_YAW_MAX_DEG of the search's and the turned pose still reaches the
        type's floor. The search (rack_refit) turns in 0.5 deg steps around the finder's turn, and its score is flat
        in turn: T046 moved_9 and moved_10 kept 1.79 and 1.58 deg errors. The centre stays the search's (the bar
        estimate's centre carries the bars' seen sides, see _confirm_shifts)."""
        rt = self.types[r["type"]]
        y = r["bar_est"][1]
        dy = (y - r["yaw"] + math.pi / 2) % math.pi - math.pi / 2
        if dy == 0.0 or abs(math.degrees(dy)) > FINE_YAW_MAX_DEG:
            return
        ny = (r["yaw"] + dy + math.pi / 2) % math.pi - math.pi / 2
        ch = self.A.rack_check(om, rt, r["centre"], ny)
        if ch["ratio2"] >= self._floor(rt):
            r.update(yaw=round(float(ny), 5), check=ch)

    @staticmethod
    def _fine_pose(om, rt, centre, yaw):
        """Step 3 (replaces step 2's fine grid, whose best-score plateau is lopsided: the count of tested cells changes
        with the pose): agent_id.rack_refit's pose refined by the grid's bars themselves. The ortho cells at the grid's
        height inside the footprint that lie on a bar (not at a crossing) give each bar's offset from where the pose
        puts it: their mean offset across the bars is the centre's error, and its change along the bars the turn.
        FINE_ITERS rounds. Sub-millimetre: hundreds of cells, at every phase against the 2.5 mm cells."""
        c = np.asarray(centre, float).copy()
        y = float(yaw)
        w, d = rt.size_xy
        r = math.hypot(w, d) / 2
        a, b = om.cell(c - r - 2 * A.RES), om.cell(c + r + 2 * A.RES) + 1
        a, b = np.clip(a, 0, A.N), np.clip(b, 0, A.N)
        ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
        z = om.Z[ii, jj]
        ok = np.isfinite(z) & (np.abs(z - rt.grid_z) <= A.CHECK_BAND_M)
        wx, wy = ii[ok] * A.RES - A.HALF + A.RES / 2, jj[ok] * A.RES - A.HALF + A.RES / 2
        on = rt.bar / 2 + A.RES / 2
        for _ in range(FINE_ITERS):
            cs, sn = math.cos(y), math.sin(y)
            x = (wx - c[0]) * cs + (wy - c[1]) * sn
            v = -(wx - c[0]) * sn + (wy - c[1]) * cs
            inside = (np.abs(x) <= w / 2 - A.CHECK_INSET_M) & (np.abs(v) <= d / 2 - A.CHECK_INSET_M)
            mx = ((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2
            my = ((v + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2
            xb = inside & (np.abs(mx) <= on) & (np.abs(my) > on)        # on a bar across x (x constant)
            yb = inside & (np.abs(my) <= on) & (np.abs(mx) > on)
            if xb.sum() < FINE_MIN_CELLS or yb.sum() < FINE_MIN_CELLS:
                break
            dx, dy = float(mx[xb].mean()), float(my[yb].mean())
            # a turn by t moves a bar across x by -t v along it, a bar across y by +t x
            vx, xx = v[xb] - v[xb].mean(), x[yb] - x[yb].mean()
            sx = -float((vx * (mx[xb] - dx)).sum() / max((vx * vx).sum(), 1e-12))
            sy = float((xx * (my[yb] - dy)).sum() / max((xx * xx).sum(), 1e-12))
            nx_, ny_ = int(xb.sum()), int(yb.sum())
            dt = (sx * nx_ + sy * ny_) / (nx_ + ny_)
            c = c + np.array([dx * cs - dy * sn, dx * sn + dy * cs])
            y += dt * FINE_TURN
        return c, y

    def _cover(self, r, boxes):
        """The share of a rack's box that the change boxes cover (their overlaps added, at most 1)."""
        x0, y0, x1, y1 = self._rack_box(r)
        area = sum(max(0.0, min(x1, b[2]) - max(x0, b[0])) * max(0.0, min(y1, b[3]) - max(y0, b[1])) for b in boxes)
        return min(1.0, area / max((x1 - x0) * (y1 - y0), 1e-9))

    def _confirm_shifts(self, frame, depth, occl):
        """Step 1 review: a rack that still passes its check but may have shifted. Each frame with the rack clear of
        the robot, agent_id.rack_refit runs on that frame's ortho map of the rack; n_shift refits that pass the
        check and agree within SHIFT_AGREE_M confirm a pose. It is "rack_shifted" when it lies SHIFT_MIN_M or more
        (or SHIFT_MIN_DEG) from the map's pose; the rack's pose is then updated and its slots identified again.
        Informational: the controller's own rack offsets are separate (D20, D53)."""
        ev = []
        for k in list(self.shift_watch):
            w, r = self.shift_watch[k], self.racks[k]
            rt = self.types[r["type"]]
            if self.frames < w.get("start", 0):
                continue
            w["tries"] += 1
            if r["present"] and not self.A.rack_under_arm(occl, self.calib, rt, r):
                om, _, _ = self._local_ortho(depth, occl, frame.rgb, [self._rack_box(r)], A.REFIT_SPAN_M + 0.01)
                c2, y2, ch2 = self.A.rack_refit(om, rt, r["centre"], r["yaw"])
                if self._passes(rt, ch2):
                    w["est"].append(self._fine_pose(om, rt, c2, y2))
            if len(w["est"]) >= self.n_shift:
                C = np.array([e[0] for e in w["est"]])
                cm = C.mean(axis=0)
                base_c, base_y = r.get("bar_est", (r["centre"], r["yaw"]))
                ym = float(np.mean([(e[1] - base_y + math.pi / 2) % math.pi - math.pi / 2 for e in w["est"]])) + base_y
                spread = float(np.max(np.hypot(*(C - cm).T)))
                # the shift is the bar estimate's change: its bias (the bars' sides the camera sees) is in both
                move = cm - np.asarray(base_c, float)
                turn = (ym - base_y + math.pi / 2) % math.pi - math.pi / 2
                dxy = float(np.hypot(*move))
                dyaw = math.degrees(abs(turn))
                if spread <= SHIFT_AGREE_M and (dxy >= SHIFT_MIN_M or dyaw >= SHIFT_MIN_DEG):
                    old = {"centre": r["centre"], "yaw": r["yaw"], "yaw_full": r.get("yaw_full")}
                    flip = round(((r.get("yaw_full", r["yaw"]) - r["yaw"]) % (2 * math.pi)) / math.pi) % 2
                    nc = np.asarray(r["centre"], float) + move
                    ny = r["yaw"] + turn
                    yf = (ny + flip * math.pi + math.pi) % (2 * math.pi) - math.pi
                    r.update(centre=[round(float(nc[0]), 5), round(float(nc[1]), 5)], yaw=round(ny, 5),
                             yaw_full=round(yf, 5), bar_est=(cm, ym))
                    ev.append(_ev(frame.t_capture, "rack_shifted", {"kind": "rack", "rack": k, "type": r["type"]},
                                  shift_mm=round(dxy * 1000, 2), turn_deg=round(dyaw, 2), frames=len(w["est"]),
                                  spread_mm=round(spread * 1000, 2),
                                  **{"from": old, "to": {"centre": r["centre"], "yaw": r["yaw"]}}))
                    self._build_areas()
                del self.shift_watch[k]
                self.force_boxes.append(self._rack_box(r))      # its slots, at the confirmed pose
            elif w["tries"] >= self.n_shift_tries:
                del self.shift_watch[k]
                self.force_boxes.append(self._rack_box(r))
        return ev

    def _read_mark(self, t, k, Psel, col, occl, om=None, **extra):
        """The A1 mark of a rack first seen or moved (agent_id.read_mark; no read with a corner hidden). v5: the L on
        the fused map's cells or the side tab (agent_id_v5.read_side_mark), unread when the arm hides a mark spot from
        every camera (as agent_id_v5.locate)."""
        r = self.racks[k]
        rt = self.types[r["type"]]
        if self.v5:
            V = self.A
            m = (V.read_side_mark(om, rt, r["centre"], r["yaw"]) if rt.name in V.SIDE_MARK_TYPES
                 else V.read_mark(Psel, col, rt, r["centre"], r["yaw"]))
            if m["status"] == "ok" and any(V.hidden_in_all(self._views(occl), *sp) for sp in V.mark_spots(rt, r)):
                m = {"status": "unread", "reason": "a corner hidden by the arm"}
        else:
            m = A.read_mark(Psel, col, rt, r["centre"], r["yaw"])
            if m["status"] == "ok" and A.corners_hidden(occl, self.calib, rt, r):
                m = {"status": "unread", "reason": "a corner hidden by the arm"}
        r["mark"] = m
        r["yaw_full"] = m["yaw"] if m["status"] == "ok" else r["yaw"]
        r["orientation"] = "read" if m["status"] == "ok" else "unread"
        return self._mark_event(t, k, **extra)

    def _persistent(self, key, rec, box):
        """A noisy camera: a slot's class change without depth evidence, given by BLOCKED_AGREE looks K frames
        apart (a second look is asked for each time). True when it is taken."""
        sig = (rec["class"], rec["conf"] < A.CONF_MIN)
        b = self.blocked.get(key)
        if b is None or b["sig"] != sig:
            b = {"sig": sig, "n": 0, "last": -(1 << 30)}
        if self.frames - b["last"] >= self.K:
            b["n"] += 1
            b["last"] = self.frames
        self.blocked[key] = b
        if b["n"] >= BLOCKED_AGREE:
            del self.blocked[key]
            self.tent.pop(("blocked", key), None)
            return True
        if box is not None and self.frames - self.flicker.get(key, -(1 << 30)) >= self.n_quiet:
            self.tent[("blocked", key)] = {"class": None, "low": False, "due": self.frames + self.K, "box": box,
                                           "asked": False}
        return False

    def _fresh_new(self, k, t):
        """Racks of rack k's type found anew (not a first sight) within MOVE_LINK_S and not yet linked to a move."""
        typ = self.racks[k]["type"]
        return [j for j, q in enumerate(self.racks) if j != k and q["present"] and q["type"] == typ
                and q.get("new_t") is not None and t - q["new_t"] <= MOVE_LINK_S and not q.get("moved_from_t")]

    def _rack_unconfirmed(self, k, outcome, pose):
        """A noisy camera: a rack failing its check is taken as moved ("near", at pose) or gone only when a second look
        K frames later finds the same (near: within RACK_AGREE_M of the same pose). True while it waits."""
        tkey = ("rack", k)
        w = self.tent.get(tkey)
        agree = (w is not None and w["class"] == outcome
                 and (outcome == "gone" or math.hypot(pose[0] - w["pose"][0], pose[1] - w["pose"][1]) <= RACK_AGREE_M))
        if agree and w["asked"]:
            del self.tent[tkey]
            return False
        if not agree:
            self.tent[tkey] = {"class": outcome, "pose": [float(v) for v in pose], "low": False,
                               "due": self.frames + self.K, "box": self._rack_box(self.racks[k]), "asked": False}
        return True

    def _unconfirmed(self, tkey, rec, old, box):
        """A noisy camera: a slot's new class is taken only when a second look K frames later (a new window of
        frames) gives it too; until then the map keeps what it had. True while it waits."""
        same = (old is not None and old["class"] == rec["class"] and old.get("out_of_place") == rec["out_of_place"]
                and (old.get("conf", 0.0) >= A.CONF_MIN) == (rec["conf"] >= A.CONF_MIN))
        if same or box is None:
            self.tent.pop(tkey, None)
            return False
        w = self.tent.get(tkey)
        if w is not None and w["class"] == rec["class"] and w["low"] == (rec["conf"] < A.CONF_MIN) and w["asked"]:
            del self.tent[tkey]
            return False
        if w is None or w["class"] != rec["class"] or w["low"] != (rec["conf"] < A.CONF_MIN):
            self.tent[tkey] = {"class": rec["class"], "low": rec["conf"] < A.CONF_MIN, "due": self.frames + self.K,
                               "box": box, "asked": False}
        return True

    def _slot_change(self, t, key, rec):
        old = self.slots.get(key, {"class": None})
        was, now = old["class"], rec["class"]
        where = self._where(("slot", *key))
        if now == "none":
            return [_ev(t, "object_gone", where, was=was)] if was not in (None, "none") else []
        if (was == now and old.get("out_of_place") == rec["out_of_place"]
                and (old.get("conf", 0.0) >= A.CONF_MIN) == (rec["conf"] >= A.CONF_MIN)):
            return []
        ev = [_ev(t, "object_new", where, cls=now, conf=round(rec["conf"], 3), was=was,
                  **({"first_seen": True} if was is None else {}))]
        if rec["out_of_place"]:
            ev.append(self._oop_event(t, where, rec))
        return ev

    def _free_change(self, t, found, near, occl, waiting):
        """The objects on the table in the changed area: found again (same class within FREE_MATCH_M), new, or gone.
        One still hidden, or waiting for a clear view, is kept as it was."""
        ev, keep, olds = [], [], []
        for o in self.free:
            hid = (self.A.hidden_by_mask(occl, self.calib, o["centre"], 0.03, 0.0, A.HIDDEN_TOP_M)
                   or any(math.hypot(o["centre"][0] - w["centre"][0], o["centre"][1] - w["centre"][1]) <= w["rad"]
                          for w in waiting))
            (olds if near(o["centre"], FREE_KEEP_M) and not hid else keep).append(o)
        used = set()
        for f in found:
            best = None
            for j, o in enumerate(olds):
                d = math.hypot(f["centre"][0] - o["centre"][0], f["centre"][1] - o["centre"][1])
                if j not in used and o["class"] == f["class"] and d <= FREE_MATCH_M and (best is None or d < best[0]):
                    best = (d, j)
            other = None
            if best is None and self._evid is not None:     # a noisy camera: the same object, read as another class
                for j, o in enumerate(olds):
                    d = math.hypot(f["centre"][0] - o["centre"][0], f["centre"][1] - o["centre"][1])
                    if j not in used and d <= FREE_MATCH_M and (other is None or d < other[0]):
                        other = (d, j)
            if best is not None:
                used.add(best[1])
            elif other is not None and max(self._count_evidence("appear", f["centre"], EVID_FREE_M),
                                           self._count_evidence("vanish", f["centre"], EVID_FREE_M)) < EVID_MIN:
                used.add(other[1])      # no depth change there: it stays as the map had it
                keep.append(olds[other[1]])
                continue
            elif self._evid is not None and any(
                    o["class"] == f["class"] and math.hypot(f["centre"][0] - o["centre"][0],
                                                            f["centre"][1] - o["centre"][1]) <= FREE_MATCH_M
                    for o in keep):
                continue            # a noisy camera: already in the map (kept while hidden, or found twice)
            elif other is None and self._count_evidence("appear", f["centre"], EVID_FREE_M) < EVID_MIN:
                continue            # a noisy camera: no depth change where it would be (an identification flicker)
            else:
                where = {"kind": "table", "centre": [round(c, 3) for c in f["centre"]]}
                ev.append(_ev(t, "object_new", where, cls=f["class"], conf=round(f["conf"], 3), pose=f["pose"]))
                if f["out_of_place"]:
                    ev.append(self._oop_event(t, where, f))
            keep.append(f)
        for j, o in enumerate(olds):
            if j not in used and self._count_evidence("vanish", o["centre"], EVID_FREE_M) < EVID_MIN:
                keep.append(o)      # a noisy camera: nothing left that spot (not found again is not gone)
            elif j not in used:
                ev.append(_ev(t, "object_gone", {"kind": "table", "centre": [round(c, 3) for c in o["centre"]]},
                              was=o["class"]))
        self.free = keep
        return ev

    # --- the map -------------------------------------------------------------------------------------------------------
    def snapshot(self):
        def q(v):
            return None if v is None else round(float(v), 4)
        racks = [{"type": r["type"], "centre": r["centre"], "yaw": r["yaw"], "yaw_full": r.get("yaw_full"),
                  "orientation": r.get("orientation"), "checked": bool(r["checked"]), "present": r["present"],
                  "last_seen_t": q(r.get("last_seen_t"))} for r in self.racks]
        slots = []
        for (k, i, j), s in sorted(self.slots.items()):
            st = self.astate.get(("slot", k, i, j), {})
            hidden_now = st.get("hidden_since") is not None
            state = ("unknown" if s["class"] is None else "seen" if not hidden_now
                     else "uncertain" if st.get("entered_t") is not None and st.get("explained_t") is None
                     else "remembered")      # D82: hidden, and kept as last seen (or as the robot left it)
            slots.append({"rack": k, "slot": [i, j], "class": s["class"], "conf": round(s["conf"], 3),
                          "out_of_place": s["out_of_place"], "last_seen_t": q(st.get("last_seen_t")),
                          "hidden_since": q(st.get("hidden_since")), "state": state,
                          **({"robot_t": s["robot_t"]} if "robot_t" in s else {})})
        free = [{"centre": [round(c, 4) for c in o["centre"]], "class": o["class"], "conf": round(o["conf"], 3),
                 "pose": o["pose"], "out_of_place": o["out_of_place"], "last_seen_t": q(o["last_seen_t"])}
                for o in self.free]
        hidden = ([{"where": self._where(k), "since": q(self.astate[k]["hidden_since"])}
                   for a, k in enumerate(self.akeys) if self.ahidden[a]]
                  + [{"where": p["where"], "since": q(p["since"]), "pending": True} for p in self.pending])

        def stats(v):
            v = np.array(v) if v else np.zeros(1)
            return {"n": len(v), "mean": round(float(v.mean()), 4), "p95": round(float(np.percentile(v, 95)), 4),
                    "max": round(float(v.max()), 4)}
        timing = {"frames": self.frames, "initial_s": self.times["initial"],
                  "initial_cpu_s": self.times.get("initial_cpu"), "per_frame_s": stats(self.times["frame"]),
                  "per_frame_cpu_s": stats(self.times["frame_cpu"]),
                  "reidentify_s": stats(self.times["reidentify"]), "last_frame": self.last_timing}
        blind = [{"kind": "robot_base", "centre": [0.0, 0.0], "radius_m": BASE_SKIP_M,
                  "note": "no hidden alerts here: the robot's own zone, hidden by the shoulder and upper arm most of "
                          "the time; changes here are judged whenever they are seen"}]
        if self.out_of_view:
            blind.append({"kind": "out_of_view", "tiles": self.out_of_view, "tile_m": TILE_M,
                          "note": "table tiles outside the camera's image: never seen"})
        return {"t": q(self.t), "agent": self.agent_name, "model": self.model, "racks": racks, "slots": slots,
                "free_objects": free, "hidden": hidden, "blind_zones": blind, "robot_events": self.robot_log,
                "timing_s": timing}
