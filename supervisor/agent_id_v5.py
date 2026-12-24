"""The AI agent for object identification, version 5 (T037, D71). A copy of supervisor/agent_id.py (v4, frozen with its
model: the registered T028-T030 runs depend on it) with the changes below; everything else is v4's.

v5 changes (step 1: holders, marks, cameras; the network is retrained in step 2):
  - holders: the cell's real ones (RACK_TYPES): the tube racks rack15 and rack50, the Alpaqua A000280-grid cryovial rack
    rackSBS24 (D70) and the bottle locating plates plateB100 and plateB250 (D67); objects: the named products (ITEMS:
    the Corning 430659 cryovial in place of the T024 cryo2);
  - two cameras: the overhead and corner D455 (D66). Each view's points (its own calibration and robot mask) go into
    one fused ortho map (fuse): the overhead camera's cell where it has one, the corner camera's where it has none (the
    arm, depth gaps); the height map is smoothed, edge-keeping (smooth_heights), against the D455 noise. Every later
    step reads the fused map;
  - holder finder (find_holders): v4's region search and fit on the fused map's cells, then each candidate checked
    (rack_check); where candidates of several types claim one place (the two plates share the 15 mm band and differ by
    77 mm of footprint against an 80 mm tolerance), the best check is kept: the pitch separates them;
  - rack_check: the inset from a bar's edges shrinks for thin bars (the A000280's 6 mm bars left no cell at v4's 3 mm);
    a holder's solid border counts as top;
  - marks: the tube racks keep the raised L (read_mark, on the fused map's cells); the new holders carry a side tab
    (sim/cell.py side_mark_box: outside the -x edge at the A1 end, as high as the holder), read by read_side_mark;
  - CameraCalib.points: no depth gives no point, without arithmetic on NaN (v4's matmul warning, T035).
v5 changes, step 2 (the look and the network):
  - IdentificationAgentV5.look(views): locate (above), then v4's proposals, classifier, rules and report, on the fused
    map; a proposal is "not visible" only when the arm hides it from every camera (hidden_in_all);
  - the crop has a 7th channel: the cells the corner camera gave (its depth is the noisier), so the network knows;
  - every position of a holder is proposed; an object in a position its holder leaves unused (the SBS rack's rows B
    and D) is out of place (Main Reviewer's decision e, T037 step 1);
  - a slot's measured top for the height rule is the 90th percentile of the hole's cells, not their maximum (the
    D455's noise and flying readings raise a maximum);
  - the holder table can be another (types, expects): the T029 comparison on the T024 world runs v5 with v4's holders.

v4's description, for the parts kept. The AI agent for object identification (T024, D57; the rack mark D61). It
replaces D29's holding network.

Inputs at runtime, and nothing else: one colour image and one depth image from the fixed overhead camera rack_rgbd,
with the camera's fixed calibration (pose and intrinsics), and the fixed geometry of the known rack types and objects
(sim/labware.py). It never reads object poses, contacts or any simulator truth: truth is used only by the dataset tool
(labels) and by the evaluation (scoring), tools/t024_*.py.

One look (IdentificationAgent.look):
  1. Ortho map: every depth pixel to a world point; the highest point per 2.5 mm cell of the table gives a
     top-down height and colour map (fixed geometry).
  2. Racks (fixed geometry, as vision.find_rack): for each rack type, the regions of points at its grid height of
     about its size, fitted to the grid's top surface: type, centre and yaw modulo a half turn.
  3. Orientation mark (fixed geometry, D61): the raised blue L on the A1 corner is looked for at the two corners the
     half turn leaves open. A read needs the mark at one corner (depth: points at mark height; colour: mostly blue)
     and the bare grid seen at the other, and nothing at mark height at the two remaining corners. Anything else
     is "unread": the agent does not guess.
  4. Proposals: every slot of every rack found (a disc of the slot), and every connected group of points above
     the table outside the racks and away from the robot.
  5. Classifier (the trained part, IdNet): a 64 x 64 crop of the ortho map around each proposal (height, colour,
     mask), plus a few size measurements, gives the class (tube15, tube50, bottle100, bottle250, cryovial, other,
     none) and, for an object, standing or lying.
  6. Out of place (fixed rules): an object on the table; an object in a slot whose rack type expects another class;
     an unexpected object ("other"). A proposal with low confidence is reported as unidentified.

Authority (D57): the agent proposes and the fixed checks decide. Its report is an input: the supervisor uses only
the mark reading, to choose between the two orientations the fixed contents check leaves open for a moved rack
(tools/t007_recovery_check.py relocate), and only when the read is confirmed; otherwise it reports to the operator.
"""
import math
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

import cell_config as cfg
import labware as lw

ENABLED = False             # the "agent off" switch: off, version 2 runs exactly as before (no call, no mark)

RES = 0.0025                # ortho map cell, metres
HALF = 0.80                 # the table's half size; the ortho map covers [-HALF, HALF]^2
N = int(round(2 * HALF / RES))
ROBOT_ABOVE_M = 0.30        # points higher than this are the robot (no object or rack is taller than 0.17 m)
ROBOT_BASE_R = 0.17         # and points within this of the arm's base axis
FREE_ABOVE_M = 0.006        # a free object: points this far above the table
FREE_MIN_CELLS = 10         # smaller groups are noise
FREE_SIGMA_K = 3.0          # v5: and cells this many sigma of their camera's depth noise above the table
FREE_SMALL_CELLS = 20       # v5 (T033 step 4a note): a free group smaller than this is kept only if its cells stand
FREE_SMALL_SIGMA_K = 5.0    # clearly above the noise (90th percentile of height / its camera's depth sigma at least
                            # this); tuned on val 100-139 (k1 and the map's n10 input), confirmed on val 140-169: noise
                            # groups kept -75 % and more, no object lost (docs/T037-ai-agent-v5.md 10.6b). An exact
                            # map (sigma 0) keeps every group of FREE_MIN_CELLS
FREE_TALL_M = 0.030         # step 3: a group smaller than FREE_MIN_CELLS is kept if it has FREE_TALL_MIN_CELLS cells
FREE_TALL_MIN_CELLS = 5     # standing this high (90th percentile): an upright cryovial's top is about 18 cells, and where
                            # the depth is lost around its edge (T029's depth conditions) 9 were left
GROUP_M = 0.010             # free groups closer than this are one proposal
RACK_MARGIN_M = 0.015       # free proposals start this far outside a rack's footprint
BAND_M = 0.003              # the grid-height band (as vision.RACK_Z_BAND_M)
CROP = 64                   # crop side, cells
CROP_RES = 0.0025           # crop cell (the ortho map's)
MARK_MIN_PTS = 20           # mark points needed at the read corner
MARK_NEG_PTS = 4            # at most this many mark-height points at a corner without the mark
MARK_BLUE_MIN = 0.6         # share of blue points among the mark points
GRID_SEEN_MIN = 20          # grid-top points needed at the corner without the mark (its absence is seen)
CONF_MIN = 0.80             # a class probability below this: "unidentified"
ROBOT_MASK = True           # v3: mask the robot (from its joint readings) in every look of the cell link
ROBOT_MASK_GROW_PX = 6      # v3: the robot's outline in the image grown by this (its outline is from its model)
HIDDEN_TOP_M = 0.17         # a proposal's column up to this height must be clear of the robot to be labelled
LEVEL = True                # v3: heights from the table's plane measured in each look (level())
LEVEL_BAND_M, LEVEL_KEEP_M, LEVEL_MAX_SLOPE = 0.012, 0.003, 0.02
PLAUSIBLE_GATE = True       # v3: a class that does not fit the slot or the measured top height is "unidentified"
PLAUSIBLE_LO_M, PLAUSIBLE_HI_M, PLAUSIBLE_REL = 0.015, 0.010, 0.10   # accepted top: h - 15 mm - 10 % to h + 10 mm + 10 %
EMPTY_GATE = True           # v2.1: a seen hole with nothing above the base is empty (fixed rule before the network)
EMPTY_ABOVE_M = 0.008       # an object in a hole stands at least this far above the rack's base (a cryovial: 48 mm)
EMPTY_HIGH_MAX = 3          # fewer cells above that: nothing in the hole
EMPTY_SEEN_MIN = 0.25       # the rule applies only when at least this share of the hole is seen
RACK_CHECK = True           # T029: a rack whose grid does not lie where it was placed is "unchecked" (no slot labels)
REFIT = True                # T029: a rack failing the check is searched again (rack_refit) before it is left unchecked
REFIT_SPAN_M, REFIT_SPAN_DEG = 0.025, 2.0
REFIT_CHUNK = 32          # T030: trial poses scored together per batch (memory, not results)
CHECK_MIN = 0.88            # T029: rack_check's ratio2 below this: unchecked (development: correct racks 0.89 or more)
CHECK_INSET_M = 0.003       # rack_check tests cells this far inside a bar's edges
CHECK_BAND_M = 0.005        # a bar cell within this of the grid's height is a hit; this far below it, a miss
TORCH_THREADS = 2         # a look classifies about 100 small crops: two threads are enough, and leave the cores to the cell
CHECKPOINT = Path(__file__).resolve().parents[1] / "supervisor" / "agent_id_v5_model.pt"
CHECKPOINT_V4 = Path(__file__).resolve().parents[1] / "supervisor" / "agent_id_model.pt"   # step 1: v4's network

# v5: the holders and objects of the cell (D67, D70); the T024 test racks (rackC2, rackB100, rackB250) are not in it.
RACK_TYPES = {"rack15": cfg.RACK_15, "rack50": cfg.RACK_50, "rackSBS24": lw.RACK_SBS24, "plateB100": lw.PLATE_B100,
              "plateB250": lw.PLATE_B250}
RACK_EXPECTS = {"rack15": "tube15", "rack50": "tube50", "rackSBS24": "cryovial", "plateB100": "bottle100",
                "plateB250": "bottle250"}
ITEMS = {**lw.ITEMS, "cryovial": lw.CORNING_430659}
SIDE_MARK_TYPES = ("rackSBS24", "plateB100", "plateB250")    # as sim/cell.py SIDE_MARK_TYPES
SMOOTH = True               # v5: the fused height map smoothed (smooth_heights) against the D455 noise
SMOOTH_M = 0.008            # neighbours within this height of a cell are averaged with it (edges kept)
CHECK_BAR_KEEP_M = 0.00125  # v5: rack_check keeps at least this half width of a bar (thin bars: smaller inset)
SIDE_SHRINK_M = 0.002       # the side tab's box read this far inside its edges
SIDE_MIN_CELLS = 8          # seen cells needed in a tab box (of about 20) for "tab"
SIDE_BARE_MIN_CELLS = 4     # bare: fewer cells needed (the table cannot be seen where the tab stands)
SIDE_LOW_M = 0.02          # side-tab cells more than this below the table are dropped
SIDE_TAB_Z = 0.6            # "tab": the box's median height above this share of the holder's height
SIDE_BARE_Z = 0.5           # "bare" (the table seen there), and nothing at a side corner: median below this share
SIDE_BARE_BLUE_MAX = 0.2    # "bare": at most this share of the seen cells blue (the tab is blue at every height)
MARK_MIN_CELLS = 13         # v5 L mark on the ortho cells: v4's pixel counts (MARK_MIN_PTS 20, GRID_SEEN_MIN 20) over
GRID_SEEN_MIN_CELLS = 13    # the pixels per 2.5 mm cell of v4's camera at the grids (about 1.6)
DUP_M = 0.05                # candidates of different types closer than this claim one place
CHECK_MODE = "agree"        # v5 (locate): "agree" (below) or "ratio" (v4's: ratio2 >= CHECK_MIN, refit if not)
CHECK_AGREE_M, CHECK_AGREE_DEG = 0.005, 2.5
CHECK_AGREE_DEG_TYPE = {"rackSBS24": 3.0}
                            # step 2, second setting (T034 step 7: a moved 100 mL plate turned 1.5 deg, SBS 1.5 to
                            # 2 deg): per type on val 100-219 (every holder is found without a prior pose, so each is
                            # "moved" for the finder), right holders clear of the arm turned at most 2.0 deg (rack15,
                            # rack50, both plates) and 3.0 deg (SBS: 6 of 60 above 2.0); no pose more than 10 mm off
                            # reached its floor with the turn anywhere up to the search's reach (3 deg): wrong poses
                            # fail on the move. So one search step (0.5 deg) above the largest right turn: 2.5 deg, SBS
                            # 3.0 deg (SBS right holders checked 47 -> 49 of 60). Use agree_deg(type)
                            # step 2: the turn allowed was 1.5 deg. The search turns in 0.5 deg steps, so a right holder
                            # whose search turned by exactly 1.5 deg failed on rounding, and the SBS rack (thin bars, a
                            # flat yaw measure) often turns 1.5 to 2 deg while its centre stays within 3 mm: 21 of 74
                            # right SBS racks clear of the arm were unchecked in the 150 test scenes (5 inspected: search
                            # moved 0 to 1.25 mm, turned 1.5 or 2.0 deg). Wrong poses fail on the move (a pitch, 16 to
                            # 27 mm), not the turn. 2 deg is the coarse stage's span (the fine stage can reach 3 deg)
CHECK_FLOOR = {"rack15": 0.68, "rack50": 0.65, "rackSBS24": 0.75, "plateB100": 0.82, "plateB250": 0.70}
                            # step 2 (decision a): tuned on val scenes 100-219 (t037_finder.py floors, every floor 0,
                            # the agree turn at 2 deg): the lowest ratio of a right holder (type, centre within 5 mm)
                            # clear of the arm less 0.03, raised to 0.01 above any pose more than 10 mm off that the
                            # search agreed with clear of the arm, rounded up to 0.01. Only the SBS is raised: a pose
                            # one pitch (19.7 mm) off at 0.733. Step 1's values (30 dev scenes) were 0.72 / 0.72 /
                            # 0.60 / 0.82 / 0.82
CHECK_FLOOR_ARM = 0.82      # a holder under the arm (no search): its found pose's ratio at least this. Tuning: under the
                            # arm, wrong poses 36 to 39 mm off reached 0.38 to 0.77 and right ones 0.71 to 0.93, so the
                            # type floors would pass wrong poses there; 0.82 is the highest wrong one (0.77) plus 0.05
CHECK_FLOOR_ARM_TYPE = {"rackB100": 0.85}   # step 3: T024's 100 mL plate under the arm (T029 arm condition, tuning
                            # seeds 37 380 000 + 0 to 119): right poses 0.993 to 1.0, poses 9.3 and 10.1 mm off 0.83 to 0.84
EDGE_ARM_MIN = 2.25         # step 3: a holder under the arm is checked only if edge_cue's weaker axis reaches this. Tuning
                            # (T029 arm condition, tuning seeds; val 100-279 on the D455): right poses 2.45 and up, poses one
                            # pitch off (30 to 36 mm) 2.0: the end the arm hides counts 1, the other end's strips fail
CHECK_FLOOR_OTHER = 0.72    # a holder table with other types (the T024 world's test racks, the T029 comparison only)
                            # development (30 dev scenes, the D455, right pose): lowest ratio2 0.76 / 0.82 / 0.66 /
                            # 0.88 / 0.91, less a margin; to be fixed on more scenes in step 2
FLYING = True               # v5: depth readings between the two sides of a depth step are dropped (drop_flying)
FLYING_STEP_M = 0.015       # a step: the 3 x 3 neighbourhood's depths span more than this
FLYING_MID = 0.25           # a reading farther than this share of the span from both sides is a mixed one
NOISE_SUBPIXEL_PX = 0.08    # the camera's disparity noise and stereo baseline (D455 datasheet values, as T032's model:
STEREO_BASELINE_M = 0.095   # docs/T032-d455-model.md section 5): sigma_z = z^2 s / (f B), the camera's specification
CHECK_SIGMA_K = 1.6         # v5: rack_check's band per cell: this many sigma of its camera at its depth, at least
                            # CHECK_BAND_M (v4's 5 mm), at most half the holder's height (so the table is always a miss)


def _rot2(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class CameraCalib:
    """The fixed overhead camera: pose and intrinsics (from the mount and the model, as a lab calibration)."""

    def __init__(self, pos, rot, fovy_deg, size):
        self.pos, self.rot = np.asarray(pos, float), np.asarray(rot, float)
        self.w, self.h = size
        self.f = (self.h / 2) / math.tan(math.radians(fovy_deg) / 2)
        self.cx, self.cy = (self.w - 1) / 2, (self.h - 1) / 2
        uu, vv = np.meshgrid(np.arange(self.w), np.arange(self.h))
        self._rx = (uu - self.cx) / self.f
        self._ry = -(vv - self.cy) / self.f

    @classmethod
    def from_config(cls):
        """The calibration from the cell's configuration only (the camera's mounted position, aim, roll and lens):
        what the agent uses at run time. It equals the simulator's camera pose (checked: from_model)."""
        _, pos, target, fovy, size = cfg.SUPERVISOR_CAMERA
        return cls.from_mount(pos, target, fovy, size, cfg.SUPERVISOR_CAMERA_ROLL_DEG)

    @classmethod
    def from_mount(cls, pos, target, fovy, size, roll_deg):
        """Any fixed camera's calibration from its mount (position, aim, roll) and lens (D64: the live cameras,
        sim/camera_stream.CameraSpec). from_config is the overhead camera's."""
        pos, target = np.asarray(pos, float), np.asarray(target, float)
        fwd = (target - pos) / np.linalg.norm(target - pos)
        up = np.array([0.0, 0.0, 1.0]) if abs(fwd[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
        right = np.cross(fwd, up)
        right /= np.linalg.norm(right)
        rot = np.column_stack([right, np.cross(right, fwd), -fwd])
        a = math.radians(roll_deg)                              # roll about the camera's own axis
        roll = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
        return cls(pos, rot @ roll, fovy, size)

    @classmethod
    def from_model(cls, model, data):
        """The simulator's camera pose: for checks only (from_config must match it)."""
        import mujoco
        name, _, _, _, size = cfg.SUPERVISOR_CAMERA
        cid = model.camera(name).id
        mujoco.mj_camlight(model, data)
        return cls(data.cam_xpos[cid].copy(), data.cam_xmat[cid].reshape(3, 3).copy(), model.cam_fovy[cid], size)

    def points(self, depth):
        """v5: a pixel without depth gives a NaN point, and no arithmetic is done on NaN (v4 multiplied the NaN
        through the rotation: numpy's 'invalid value in matmul' warning, T035)."""
        ok = np.isfinite(depth)
        d = np.where(ok, depth, 0.0)
        cam = np.stack([self._rx * d, self._ry * d, -d], axis=-1)
        P = cam @ self.rot.T + self.pos
        P[~ok] = np.nan
        return P

    def project(self, p):
        c = self.rot.T @ (np.asarray(p, float) - self.pos)
        return self.cx + self.f * c[0] / -c[2], self.cy - self.f * c[1] / -c[2]


def level(P):
    """Heights above the table as measured in this look (v3): fit the table's plane to the points near z = 0 and
    subtract it, so that a small error of the camera's calibration (a tilt of 0.3 degrees: up to 4 mm of height at the
    table's edge) does not move every height. Returns the corrected points and the plane (a, b, c: z = a x + b y + c)."""
    ok = np.isfinite(P[:, 2])
    idx = np.nonzero(ok & (np.abs(P[:, 2]) < LEVEL_BAND_M))[0]
    if len(idx) < 5000:
        return P, (0.0, 0.0, 0.0)
    idx = idx[:: max(1, len(idx) // 40000)]
    X = P[idx]
    keep = np.ones(len(X), bool)
    coef = np.zeros(3)
    for _ in range(3):
        A = np.column_stack([X[keep, 0], X[keep, 1], np.ones(keep.sum())])
        coef = np.linalg.lstsq(A, X[keep, 2], rcond=None)[0]
        res = X[:, 2] - (coef[0] * X[:, 0] + coef[1] * X[:, 1] + coef[2])
        keep = np.abs(res) < LEVEL_KEEP_M
    if abs(coef[0]) > LEVEL_MAX_SLOPE or abs(coef[1]) > LEVEL_MAX_SLOPE or abs(coef[2]) > LEVEL_BAND_M:
        return P, (0.0, 0.0, 0.0)            # not a plausible table: leave the calibration's heights
    Q = P.copy()
    Q[:, 2] = P[:, 2] - (coef[0] * P[:, 0] + coef[1] * P[:, 1] + coef[2])
    return Q, tuple(float(c) for c in coef)


class Ortho:
    """Top-down maps of one look: height z (nan: no point), colour, and the source pixel of each cell."""

    def __init__(self, P, rgb):
        P = P.reshape(-1, 3)
        z = P[:, 2]
        ij = np.floor((P[:, :2] + HALF) / RES).astype(np.int64)
        ok = (ij >= 0).all(axis=1) & (ij < N).all(axis=1) & np.isfinite(z)
        idx = np.nonzero(ok)[0]
        flat = ij[idx, 0] * N + ij[idx, 1]
        order = np.argsort(z[idx], kind="stable")       # the last write per cell is its highest point
        Z = np.full(N * N, np.nan, np.float32)
        PIX = np.full(N * N, -1, np.int64)
        Z[flat[order]] = z[idx][order]
        PIX[flat[order]] = idx[order]
        self.Z = Z.reshape(N, N)
        self.pix = PIX.reshape(N, N)
        col = rgb.reshape(-1, 3)
        C = np.zeros((N * N, 3), np.uint8)
        C[flat[order]] = col[idx][order]
        self.C = C.reshape(N, N, 3)
        self.P, self.rgb = P, col

    @staticmethod
    def cell(xy):
        return np.floor((np.asarray(xy, float) + HALF) / RES).astype(int)

    @staticmethod
    def centre(ij):
        return np.asarray(ij, float) * RES - HALF + RES / 2

    def sample(self, centre, yaw):
        """A CROP x CROP grid of cells around centre (world), its first axis along yaw: map indices, valid."""
        k = (np.arange(CROP) - (CROP - 1) / 2) * CROP_RES
        gx, gy = np.meshgrid(k, k, indexing="ij")
        R = _rot2(yaw)
        wx = centre[0] + R[0, 0] * gx + R[0, 1] * gy
        wy = centre[1] + R[1, 0] * gx + R[1, 1] * gy
        i = np.floor((wx + HALF) / RES).astype(int)
        j = np.floor((wy + HALF) / RES).astype(int)
        ok = (i >= 0) & (i < N) & (j >= 0) & (j < N)
        return np.clip(i, 0, N - 1), np.clip(j, 0, N - 1), ok, wx, wy


def smooth_heights(Z, tol=SMOOTH_M):
    """v5: each cell's height the mean of the cells of its 3 x 3 neighbourhood (itself included) that have a height
    within tol of its own: the D455's noise (about 3 mm per pixel at the table, mostly fixed per pixel, so averaging
    frames removes little of it) is averaged over neighbours, and an edge (a bar against a hole, a cap against the
    table) is kept, since the far side of an edge is more than tol away."""
    Zp = np.pad(Z, 1, constant_values=np.nan)
    acc = np.zeros(Z.shape, np.float64)
    cnt = np.zeros(Z.shape, np.int32)
    own = np.isfinite(Z)
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            nb = Zp[1 + di:1 + di + Z.shape[0], 1 + dj:1 + dj + Z.shape[1]]
            with np.errstate(invalid="ignore"):
                take = own & np.isfinite(nb) & (np.abs(nb - Z) <= tol)
            acc[take] += nb[take]
            cnt[take] += 1
    out = np.full(Z.shape, np.nan, np.float32)
    out[own] = (acc[own] / cnt[own]).astype(np.float32)
    return out


class FusedOrtho(Ortho):
    """v5: one ortho map from several views, each [P (points in the table frame, NaN: none), rgb]. mode "first": a cell
    takes the first view that has a point in it (the overhead camera first: its depth is the less noisy, 3 mm against 4
    to 8 mm at the corner camera); "max": the highest point of all views. Z (smoothed if smooth), Z_raw, C, pix (the
    pixel of the view the cell came from), cam (that view's index, -1: none)."""

    def __init__(self, views, mode="first", smooth=SMOOTH):
        self.parts = views          # step 3: the views' own points, for the sub-cell fit (subcell_fit)
        maps = [Ortho(v[0], v[1]) for v in views]
        Z = np.full((N, N), np.nan, np.float32)
        C = np.zeros((N, N, 3), np.uint8)
        pix = np.full((N, N), -1, np.int64)
        cam = np.full((N, N), -1, np.int8)
        sig = np.zeros((N, N), np.float32)
        for k, om in enumerate(maps):
            have = np.isfinite(om.Z)
            take = have & (~np.isfinite(Z) if mode == "first" else ~(Z >= om.Z))
            Z[take], C[take], pix[take], cam[take] = om.Z[take], om.C[take], om.pix[take], k
            if len(views[k]) > 2:
                sig[take] = views[k][2][om.pix[take]]
        self.Z_raw, self.C, self.pix, self.cam, self.sig = Z, C, pix, cam, sig
        self.Z = smooth_heights(Z) if smooth else Z
        self.views = maps

    def points(self):
        """The map's cells as points (centre x, y; height): the finder's and the mark reader's input; and their
        colours."""
        ok = np.isfinite(self.Z)
        ii, jj = np.nonzero(ok)
        P = np.column_stack([ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2, self.Z[ok]])
        return P, self.C[ok]


# --- racks -----------------------------------------------------------------------------------------------------
def _grid_extent(rt):
    """The grid's outer edges (half sizes): a holder with a footprint larger than its grid has a solid border
    beyond them (labware.FootprintRack; cell.add_holder)."""
    return rt.nx * rt.pitch / 2 + rt.bar / 2, rt.ny * rt.pitch / 2 + rt.bar / 2


def on_grid_top(rt, local_xy):
    w, d = rt.size_xy
    gx, gy = _grid_extent(rt)
    x, y = local_xy[:, 0], local_xy[:, 1]
    inside = (np.abs(x) <= w / 2) & (np.abs(y) <= d / 2)
    bx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= rt.bar / 2
    by = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= rt.bar / 2
    border = (np.abs(x) >= gx) | (np.abs(y) >= gy)              # v5: a footprint holder's solid border
    return inside & (bx | by | border)


def _fit(rt, Q, centre, yaw0, rng):
    """vision.find_rack's fine stage: the pose that puts the most grid-height points on the grid's top."""
    w, d = rt.size_xy
    allnear = Q[np.hypot(*(Q - centre).T) < math.hypot(w, d) / 2 + 0.03]
    allnear = allnear[rng.permutation(len(allnear))]
    c, yaw = np.asarray(centre, float), (yaw0 + math.pi / 2) % math.pi - math.pi / 2
    # coarse to fine; more points as the steps get finer (a random subset: the score is a count of inliers)
    for span, step, aspan, astep, npts in ((0.012, 0.003, math.radians(12), math.radians(1.5), 800),
                                           (0.003, 0.001, math.radians(1.5), math.radians(0.5), 1500),
                                           (0.001, 0.0005, math.radians(0.5), math.radians(0.125), 3000)):
        near = allnear[:npts]
        dx = np.arange(-span, span + 1e-9, step)
        da = np.arange(-aspan, aspan + 1e-9, astep)
        shifts = np.array([(x, y) for x in dx for y in dx])
        best, win = -1, []
        for a in da:
            R = _rot2(yaw + a)
            L = ((near - c) @ R)[None, :, :] - (shifts @ R)[:, None, :]          # rack frame, every shift at once
            s = on_grid_top(rt, L.reshape(-1, 2)).reshape(len(shifts), -1).sum(axis=1)
            top = int(s.max())
            hits = [(x, y, a) for (x, y) in shifts[s == top]]
            if top > best:
                best, win = top, hits
            elif top == best:
                win += hits
        win = np.array(win)
        c, yaw = c + win[:, :2].mean(axis=0), yaw + float(win[:, 2].mean())
    return c, (yaw + math.pi / 2) % math.pi - math.pi / 2, best, len(allnear)


def find_racks(P, types=None, seed=0):
    """Every rack of each type in one look: [{"type", "centre", "yaw" (modulo a half turn), "score", ...}]."""
    rng = np.random.default_rng(seed)
    out = []
    z = P[:, 2]
    tab = (np.abs(P[:, 0]) < HALF) & (np.abs(P[:, 1]) < HALF)
    for tname, rt in (types or RACK_TYPES).items():
        Q = P[tab & (np.abs(z - rt.grid_z) <= BAND_M), :2]
        if len(Q) < 200:
            continue
        cell = 0.004
        n = int(2 * HALF / cell) + 1
        ij = np.floor((Q + HALF) / cell).astype(int)
        img = np.zeros((n, n), bool)
        img[ij[:, 0], ij[:, 1]] = True
        img = ndimage.binary_closing(img, iterations=3)
        lab, nlab = ndimage.label(img)
        w, d = rt.size_xy
        sizes = ndimage.sum(img, lab, range(1, nlab + 1))
        for k in np.nonzero(sizes >= 0.12 * w * d / cell ** 2)[0] + 1:
            pts = np.argwhere(lab == k) * cell - HALF + cell / 2
            mean = pts.mean(axis=0)
            best_area, a = None, None
            for th in np.radians(np.arange(0.0, 90.0, 1.0)):
                u = np.array([math.cos(th), math.sin(th)])
                l2 = (pts - mean) @ np.column_stack([u, [-u[1], u[0]]])
                e = l2.max(axis=0) - l2.min(axis=0)
                if best_area is None or e[0] * e[1] < best_area:
                    best_area, a = e[0] * e[1], (u if e[0] >= e[1] else np.array([-u[1], u[0]]))
            loc = (pts - mean) @ np.column_stack([a, [-a[1], a[0]]])
            lo, hi = loc.min(axis=0), loc.max(axis=0)
            ext = hi - lo
            err = abs(ext[0] - max(w, d)) + abs(ext[1] - min(w, d))
            if err > 0.08:
                continue
            centre = mean + np.column_stack([a, [-a[1], a[0]]]) @ ((lo + hi) / 2)
            yaw0 = math.atan2(a[1], a[0]) - (math.pi / 2 if d > w else 0.0)
            c, yaw, score, npts = _fit(rt, Q, centre, yaw0, rng)
            out.append({"type": tname, "centre": [round(float(c[0]), 5), round(float(c[1]), 5)],
                        "yaw": round(float(yaw), 5), "score": score, "points": npts, "size_err_m": round(err, 4)})
    return out


def _bar_inset(rt):
    """v5: rack_check's inset from a bar's edges: v4's CHECK_INSET_M, less for a bar too thin to keep
    CHECK_BAR_KEEP_M of half width (the A000280's 6 mm bars: 1.75 mm; every tube rack and plate keeps v4's 3 mm)."""
    return min(CHECK_INSET_M, rt.bar / 2 - CHECK_BAR_KEEP_M)


def check_band(om, rt, ii, jj):
    """v5: rack_check's height band per cell: CHECK_SIGMA_K times the depth noise of the camera the cell came from
    (FusedOrtho.sig; 0 for an ideal view or a v4 Ortho), at least CHECK_BAND_M (v4's band), at most half the holder's
    height."""
    sig = getattr(om, "sig", None)
    if sig is None:
        return CHECK_BAND_M
    return np.clip(CHECK_SIGMA_K * sig[ii, jj], CHECK_BAND_M, max(CHECK_BAND_M, rt.grid_z / 2))


def _check_cells(rt, x, y):
    """The cells rack_check tests, in the holder frame: (inside, test, hole). test: well inside a bar or the solid
    border; hole: well inside a hole of the grid."""
    w, d = rt.size_xy
    gx, gy = _grid_extent(rt)
    ins = _bar_inset(rt)
    inside = (np.abs(x) <= w / 2 - ins) & (np.abs(y) <= d / 2 - ins)
    mx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2)
    my = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2)
    half = rt.bar / 2 - ins
    border = (np.abs(x) >= gx + ins) | (np.abs(y) >= gy + ins)
    test = inside & ((mx <= half) | (my <= half) | border)
    hole = inside & (mx >= rt.bar / 2 + ins) & (my >= rt.bar / 2 + ins) & (np.abs(x) < gx) & (np.abs(y) < gy)
    return inside, test, hole


def rack_check(om, rt, centre, yaw):
    """T029: does the rack's grid lie where the finder placed it? Every ortho-map cell well inside a bar of the placed
    grid (_bar_inset from the bar's edges; v5: or inside a solid border) is a test: the grid's top seen there (within
    CHECK_BAND_M of the grid's height) is a hit; a surface seen clearly below it (the table, a hole's floor, a lower
    part of an object) is a miss, because nothing can be seen below a bar from above; no depth, or something higher (a
    cap, an object leaning over in perspective), says nothing. Returns {"hits", "misses", "ratio"} (ratio: hits /
    (hits + misses))."""
    w, d = rt.size_xy
    r = math.hypot(w, d) / 2
    a, b = om.cell(np.asarray(centre) - r), om.cell(np.asarray(centre) + r) + 1
    a, b = np.clip(a, 0, N), np.clip(b, 0, N)
    ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
    wx, wy = ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2
    c, s = math.cos(yaw), math.sin(yaw)
    x = (wx - centre[0]) * c + (wy - centre[1]) * s
    y = -(wx - centre[0]) * s + (wy - centre[1]) * c
    inside, test, hole = _check_cells(rt, x, y)
    z = om.Z[ii, jj]
    test &= np.isfinite(z)
    band = check_band(om, rt, ii, jj)
    hits = int((test & (np.abs(z - rt.grid_z) <= band)).sum())
    misses = int((test & (z < rt.grid_z - band)).sum())
    # the grid's top seen well inside a hole of the placed grid: a bar where the placed grid has none
    stray = int((hole & np.isfinite(z) & (np.abs(z - rt.grid_z) <= BAND_M)).sum())
    return {"hits": hits, "misses": misses, "stray": stray, "ratio": round(hits / max(hits + misses, 1), 4),
            "ratio2": round(hits / max(hits + misses + stray, 1), 4)}


def agree_deg(name):
    """The "agree" rule's turn limit for a holder type (CHECK_AGREE_DEG_TYPE, else CHECK_AGREE_DEG). The search turns in
    0.5 deg steps: compare with a small tolerance (turned <= agree_deg(name) + 1e-6)."""
    return CHECK_AGREE_DEG_TYPE.get(name, CHECK_AGREE_DEG)


AGREE_SECOND = True        # step 3: a second search from the pose found when the first moved more than CHECK_AGREE_M
                            # (under strong depth noise the finder's fit can land 8 to 13 mm off), accepted only if the
                            # footprint's ends fit it at least as well as the finder's pose (edge_cue, EDGE_GATE). Step 2
                            # had it off: ungated it confirmed poses one pitch off on full 15 mL racks (16 to 29 mm).
                            # Tuning scenes, gated (docs/T037-ai-agent-v5.md 11.1): val 100-279 with full 15 mL racks
                            # and val 100-219, 0 poses more than 10 mm off confirmed; T024 world 600-639 under T029
                            # depth noise, every right holder checked
EDGE_IN_M = (0.0015, 0.006)     # step 3, the pitch cue (edge_cue): the strip just inside each end of the footprint
EDGE_OUT_M = (0.002, 0.008)     # and the strip just outside it, from the footprint's edge
EDGE_MIN_CELLS = 6              # a strip with fewer seen cells says nothing
EDGE_GATE = True                # the second agree search: its pose must fit the ends at least as well as the finder's
                                # pose (EDGE_GAIN). An absolute floor did not separate: on full 15 mL racks right
                                # poses scored 1.85 to 3.8 on the weaker axis, poses 17 to 25 mm off 2.53 to 2.6
EDGE_GAIN = 0.0                 # the searched pose's edge score (both axes summed) must reach the finder's plus this
EDGE_RECORD = True              # every holder's edge_cue at its pose is recorded (r["edges"])


AGREE_TURN_ROUNDS = 2           # step 4: up to this many more searches while the second one still turns at its span's
                                # limit (REFIT_SPAN_DEG + 1 deg) and moves at most CHECK_AGREE_M (docs/T037-ai-agent-v5.md 14)
SECOND_EDGE_MIN = 2.25          # step 5: a second-search pose needs the pitch cue's weaker axis at least this (EDGE_ARM_MIN)
HIDDEN_ONE_MAX = 0.5            # step 5: a holder with at least this share of its footprint hidden in one camera is under
                                # the arm (an SBS rack 94 % hidden in the overhead camera was confirmed 16.7 mm off)
SECOND_T037 = False             # step 6: the second search not on T037's holder table (the D455 cell). It was made for
                                # T029's depth noise on the T024 camera (11.1); on the D455 tuning sets it confirmed 12
                                # of 737 right holders, and on fresh sets two rack50 poses 34 mm and more off (ratio 0.71)
PITCH_GAIN_SECOND = 0.0         # step 6: a pose taken from the second search: its one-pitch neighbours must fit worse
                                # (tuning: such right poses' best neighbour at least 0.11 worse; 29 holders)
OTHER_MIN_HITS = 100            # step 6: a holder checked on one camera's map needs this many grid cells hit (tuning:
                                # right ones at least 153 of 118 holders)
V4_FALLBACK = True              # step 6: v4's reading for a slot v5 cannot see, on v4's own camera only (v4_fallback)
V4_FALLBACK_M = 0.010           # v4's slot within this of v5's
OTHER_CAMERA = True             # step 6: a holder half hidden in one camera but whole in another is checked on that
                                # other camera's own map (docs/T037-ai-agent-v5.md 16); off: under the arm (step 5)
UNDER_ARM_CONFIRM = False       # step 5: a holder under the arm is not confirmed (left to the table map's recheck)
PITCH_GATE = True               # step 5: refuse a checked pose when the pose one pitch over fits the ends better by
PITCH_GAIN = 0.25               # at least this (edge_cue sums). Tuning: right poses' neighbours at most 0.12 better
                                # (T029 tuning 0-119, D455 val k1 100-219, full 15 mL 100-189: 3 479 holders)
TURN_GATE = True                # step 4: a checked holder's pose is refused when the pose turned 90 deg fits the
TURN_MARGIN = 0.5               # footprint's ends better by at least this (edge_cue, both axes summed)


def type_floor(types, name):
    """Step 4: the check floor of a holder type, by holder table. The tuned floors (CHECK_FLOOR) belong to T037's table
    (RACK_TYPES); any other table (the T024 world's, whose 15 and 50 mL racks share T037's names and objects, but
    whose floors were never tuned) takes CHECK_FLOOR_OTHER for every type."""
    return CHECK_FLOOR.get(name, CHECK_FLOOR_OTHER) if types is RACK_TYPES else CHECK_FLOOR_OTHER


def edge_cue(om, rt, centre, yaw):
    """Step 3: does the footprint end where the holder ends? Per axis of the holder frame, four terms: for each of the
    two ends, the share of seen cells in the strip just inside the footprint that stand at the holder's height (at
    least half its grid height: a bar, the border or a cap) and the share in the strip just outside that are low (the
    table, or an object lower than half the grid height). A pose off along an axis by more than the strips' width (a
    pitch, or half a pitch on a full rack) loses about two of the four: one end's inside strip falls on the table and
    the other end's outside strip on the holder. A strip with fewer than EDGE_MIN_CELLS seen cells counts 0.5.
    Returns {"x": score, "y": score, "min_axis": the lower, "seen": cells per strip}."""
    w, d = rt.size_xy
    half = {"x": w / 2, "y": d / 2}
    r = math.hypot(w, d) / 2 + EDGE_OUT_M[1] + 2 * RES
    a, b = om.cell(np.asarray(centre) - r), om.cell(np.asarray(centre) + r) + 1
    a, b = np.clip(a, 0, N), np.clip(b, 0, N)
    ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
    wx, wy = ii * RES - HALF + RES / 2 - centre[0], jj * RES - HALF + RES / 2 - centre[1]
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = wx * c + wy * s, -wx * s + wy * c
    z = om.Z[ii, jj]
    fin = np.isfinite(z)
    high = fin & (z >= rt.grid_z / 2)
    out, seen = {}, {}
    for ax, (u, v) in (("x", (lx, ly)), ("y", (ly, lx))):
        h = half[ax]
        other = half["y" if ax == "x" else "x"]
        along = np.abs(v) <= other - EDGE_OUT_M[1]          # away from the corners
        score = 0.0
        for sign in (-1, 1):
            t = sign * u                                     # distance along the axis towards this end
            ins = along & (t >= h - EDGE_IN_M[1]) & (t <= h - EDGE_IN_M[0]) & fin
            outs = along & (t >= h + EDGE_OUT_M[0]) & (t <= h + EDGE_OUT_M[1]) & fin
            n_in, n_out = int(ins.sum()), int(outs.sum())
            seen[f"{ax}{'+' if sign > 0 else '-'}"] = (n_in, n_out)
            score += (high[ins].mean() if n_in >= EDGE_MIN_CELLS else 0.5)
            score += ((~high[outs]).mean() if n_out >= EDGE_MIN_CELLS else 0.5)
        out[ax] = round(float(score), 3)
    return {"x": out["x"], "y": out["y"], "min_axis": min(out["x"], out["y"]), "seen": seen}


SUBCELL_FIT = True              # step 3 (docs/T037-ai-agent-v5.md 11.2): on exact depth (views marked ideal, as T034's
                                # cell gives), the centre from the overhead camera's points, not the 2.5 mm cells
SUBCELL_SPAN_M, SUBCELL_SPAN_DEG = 0.003, 0.6
SUBCELL_PTS = 3000
SUBCELL_MAX_SIG_M = 0.0005      # only where the points' median depth noise is at most this (exact depth: 0)
SUBCELL_VIEWS = 1               # the overhead camera's points only (near-vertical rays: a depth error barely moves a
                                # point sideways; on the corner camera's oblique rays the height band biases x, y)


def subcell_fit(parts, rt, centre, yaw, seed=0):
    """Step 3: the ortho map's 2.5 mm cells limit the pose to about 1.5 mm (docs/T037-ai-agent-v5.md 10.6a). Refined
    on the cameras' own points at the grid's height (each within max(CHECK_BAND_M / 2, 2 sigma) of it): the pose
    within SUBCELL_SPAN_M and SUBCELL_SPAN_DEG that puts the most of them on the grid's top less those off it inside
    the footprint (a bar edge moves points from one to the other), the mean of the equally good poses (the plateau's
    middle). Coarse to fine (0.5 mm, 0.2 deg; then 0.1 mm, 0.05 deg). None: too few points, or depth noise above
    SUBCELL_MAX_SIG_M (on one D455 frame the noise blurs the bar edges and the fit is no better than the cells')."""
    w, d = rt.size_xy
    R = math.hypot(w, d) / 2 + 0.01
    Q, S = [], []
    for P, _, sig in parts[:SUBCELL_VIEWS]:
        ok = np.isfinite(P[:, 0])
        near = ok.copy()
        near[ok] = (np.abs(P[ok, 0] - centre[0]) < R) & (np.abs(P[ok, 1] - centre[1]) < R)
        band = np.maximum(CHECK_BAND_M / 2, 2 * sig[near])
        sel = np.abs(P[near, 2] - rt.grid_z) <= band
        Q.append(P[near][sel, :2])
        S.append(sig[near][sel])
    Q = np.concatenate(Q) if Q else np.zeros((0, 2))
    if len(Q) < 200 or float(np.median(np.concatenate(S))) > SUBCELL_MAX_SIG_M:
        return None
    if len(Q) > SUBCELL_PTS:
        Q = Q[np.random.default_rng(seed).choice(len(Q), SUBCELL_PTS, replace=False)]
    c0, y0 = np.asarray(centre, float), float(yaw)
    for span, step, aspan, astep in ((SUBCELL_SPAN_M, 0.0005, math.radians(SUBCELL_SPAN_DEG), math.radians(0.2)),
                                     (0.0006, 0.0001, math.radians(0.2), math.radians(0.05))):
        dxs = np.arange(-span, span + 1e-9, step)
        das = np.arange(-aspan, aspan + 1e-9, astep)
        sh = np.array([(dx, dy) for dx in dxs for dy in dxs])
        vals = []
        for da in das:
            c, s_ = math.cos(y0 + da), math.sin(y0 + da)
            X = Q[None, :, 0] - c0[0] - sh[:, :1]
            Y = Q[None, :, 1] - c0[1] - sh[:, 1:]
            lx, ly = X * c + Y * s_, -X * s_ + Y * c
            on = on_grid_top(rt, np.stack([lx.ravel(), ly.ravel()], axis=1)).reshape(lx.shape)
            inside = (np.abs(lx) <= w / 2) & (np.abs(ly) <= d / 2)
            vals.append(on.sum(axis=1) - (inside & ~on).sum(axis=1))
        vals = np.stack(vals, axis=1)                                   # [shift, yaw]
        k = np.argwhere(vals == vals.max())
        m = np.array([*sh[k[:, 0]].mean(axis=0), das[k[:, 1]].mean()])
        c0, y0 = c0 + m[:2], y0 + m[2]
    return [round(float(c0[0]), 5), round(float(c0[1]), 5)], round(float((y0 + math.pi / 2) % math.pi - math.pi / 2), 5)


LYING_CLASS = "lying object"    # step 3: the class reported for an object on the table whose shape says lying (classify)
LYING_REASON = "lying object on the table"      # judge's reason for it


REFIT_FOOTPRINT_FILTER = True   # T033 step 4b: _check_values skips cells outside every trial footprint (same sums)


def _check_values(om, rt, centres, yaw, box):
    """rack_check's hits - 3 (misses + stray) for many centres at one yaw, computed together (T030). Each value is the
    one rack_check gives: the same cells (box holds every cell any of the centres' own boxes holds that can count:
    only cells inside the footprint count), the same arithmetic in the same order."""
    ii, jj = box
    wx, wy = ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2
    z = om.Z[ii, jj]
    fin = np.isfinite(z)
    band = check_band(om, rt, ii, jj)
    at_grid = fin & (np.abs(z - rt.grid_z) <= band)
    below = fin & (z < rt.grid_z - band)
    stray_z = fin & (np.abs(z - rt.grid_z) <= BAND_M)
    # v5: only cells that can count (at the grid's height, below it, or a stray bar) are carried into the trial poses;
    # the others add 0 to every sum, so the values are the same
    keep = at_grid | below | stray_z
    c, s = math.cos(yaw), math.sin(yaw)
    if REFIT_FOOTPRINT_FILTER:
        # T033 step 4b (Table Map's proposal): and only cells that can lie inside the footprint of one of these centres
        # at this yaw (_check_cells counts only cells with |x| <= w/2 and |y| <= d/2 less an inset; per axis of the
        # holder frame a cell within that of some centre lies within half the size plus the centres' largest distance
        # from their mean). The sums are the same; the trial poses see a fraction of the cells
        w, d = rt.size_xy
        cm = centres.mean(axis=0)
        R = float(np.max(np.hypot(*(centres - cm).T))) + 1e-9
        ux, uy = wx - cm[0], wy - cm[1]
        keep &= (np.abs(ux * c + uy * s) <= w / 2 + R) & (np.abs(-ux * s + uy * c) <= d / 2 + R)
    wx, wy, at_grid, below, stray_z = wx[keep], wy[keep], at_grid[keep], below[keep], stray_z[keep]
    out = np.empty(len(centres), np.int64)
    for k0 in range(0, len(centres), REFIT_CHUNK):
        cc = centres[k0:k0 + REFIT_CHUNK]
        cx, cy = cc[:, 0][:, None], cc[:, 1][:, None]
        x = (wx[None] - cx) * c + (wy[None] - cy) * s
        y = -(wx[None] - cx) * s + (wy[None] - cy) * c
        inside, test, hole = _check_cells(rt, x, y)
        hits = (test & at_grid[None]).sum(axis=1)
        misses = (test & below[None]).sum(axis=1)
        stray = (hole & stray_z[None]).sum(axis=1)
        out[k0:k0 + REFIT_CHUNK] = hits - 3 * (misses + stray)
    return out


def rack_refit(om, rt, centre, yaw):
    """T029: a rack that fails rack_check is searched again around where it was placed (within REFIT_SPAN_M and
    REFIT_SPAN_DEG) for the pose that its own test likes best: the most hits, each miss or stray cell counting against
    it three times. Returns (centre, yaw, check) of that pose; the caller accepts it only if it passes rack_check.
    T030: the trial poses of each yaw are scored together (_check_values); the poses tried, their order and the choice
    (the first strictly better pose, in the order dx, dy, yaw) are those of T029's loop, so the result is the same."""
    def val(ch):
        return ch["hits"] - 3 * (ch["misses"] + ch["stray"])
    best = (val(rack_check(om, rt, centre, yaw)), np.asarray(centre, float), yaw)
    w, d = rt.size_xy
    r = math.hypot(w, d) / 2
    for span, step, aspan, astep in ((REFIT_SPAN_M, 0.005, math.radians(REFIT_SPAN_DEG), math.radians(1.0)),
                                     (0.005, 0.00125, math.radians(1.0), math.radians(0.5))):
        c0, y0 = best[1], best[2]
        dxs = np.arange(-span, span + 1e-9, step)
        das = np.arange(-aspan, aspan + 1e-9, astep)
        centres = np.array([c0 + (dx, dy) for dx in dxs for dy in dxs])
        a, b = om.cell(c0 - r - span - 2 * RES), om.cell(c0 + r + span + 2 * RES) + 1
        a, b = np.clip(a, 0, N), np.clip(b, 0, N)
        ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
        box = (ii.ravel(), jj.ravel())
        vals = np.stack([_check_values(om, rt, centres, y0 + da, box) for da in das], axis=1)   # [shift, yaw]
        flat = vals.ravel()                      # the loop's order: dx, then dy, then yaw
        k = int(np.argmax(flat))
        if flat[k] > best[0]:
            best = (int(flat[k]), centres[k // len(das)], y0 + das[k % len(das)])
    c, y = best[1], (best[2] + math.pi / 2) % math.pi - math.pi / 2
    return [round(float(c[0]), 5), round(float(c[1]), 5)], round(float(y), 5), rack_check(om, rt, c, y)


def mark_regions(rt):
    """The mark's boxes in the rack frame for each of the four corners (sx, sy): A1 is (-1, -1)."""
    import cell
    boxes = cell.mark_boxes(rt)
    return {(sx, sy): [((hs[0], hs[1]), (sx * abs(p[0]), sy * abs(p[1]))) for hs, p in boxes]
            for sx in (-1, 1) for sy in (-1, 1)}


def read_mark(P, rgb, rt, centre, yaw):
    """v5: given the fused ortho map's cells (FusedOrtho.points), not the camera's pixels; the counts are cells
    (MARK_MIN_CELLS, GRID_SEEN_MIN_CELLS). The A1 corner of a rack found at (centre, yaw modulo a half turn). Returns {"status": "ok", "yaw": the full
    yaw (A1 at local -x, -y), "flip": whether it is yaw + pi, ...} or {"status": "unread", "reason": ...}."""
    w, d = rt.size_xy
    r = math.hypot(w, d) / 2 + 0.01
    box = np.nonzero((np.abs(P[:, 0] - centre[0]) < r) & (np.abs(P[:, 1] - centre[1]) < r))[0]
    loc = (P[box, :2] - np.asarray(centre, float)) @ _rot2(yaw)
    near = (np.abs(loc[:, 0]) < w / 2 + 0.01) & (np.abs(loc[:, 1]) < d / 2 + 0.01)
    L, z = loc[near], P[box[near], 2]
    col = rgb[box[near]].astype(float) / 255.0
    mark_z = rt.grid_z + cfg.MARK_H
    counts = {}
    for corner, boxes in mark_regions(rt).items():
        inbox = np.zeros(len(L), bool)
        for (hx, hy), (px, py) in boxes:
            inbox |= (np.abs(L[:, 0] - px) <= hx + 0.001) & (np.abs(L[:, 1] - py) <= hy + 0.001)
        at_mark = inbox & (z > mark_z - 0.004) & (z < mark_z + 0.003)
        at_grid = inbox & (np.abs(z - rt.grid_z) <= BAND_M)
        c = col[at_mark]
        blue = float(np.mean((c[:, 2] > c[:, 0] + 0.2) & (c[:, 2] > c[:, 1] + 0.1))) if len(c) else 0.0
        counts[corner] = {"mark": int(at_mark.sum()), "grid": int(at_grid.sum()), "blue": round(blue, 3)}
    a, b = counts[(-1, -1)], counts[(1, 1)]
    others = max(counts[(-1, 1)]["mark"], counts[(1, -1)]["mark"])
    rec = {"corners": {f"{k[0]:+d}{k[1]:+d}": v for k, v in counts.items()}}

    def confirmed(m, o):
        return (m["mark"] >= MARK_MIN_CELLS and m["blue"] >= MARK_BLUE_MIN and o["mark"] <= MARK_NEG_PTS
                and o["grid"] >= GRID_SEEN_MIN_CELLS)
    if others > MARK_NEG_PTS:
        return {"status": "unread", "reason": "mark-height points at a side corner", **rec}
    ra, rb = confirmed(a, b), confirmed(b, a)
    if ra == rb:
        return {"status": "unread", "reason": "mark at both corners" if ra else "mark not confirmed", **rec}
    full = yaw if ra else yaw + math.pi
    return {"status": "ok", "yaw": round((full + math.pi) % (2 * math.pi) - math.pi, 5), "flip": not ra, **rec}


def side_regions(rt):
    """v5: the side tab's box (half sizes, centre; read SIDE_SHRINK_M inside its edges) in the holder frame for each of
    the four corners (sx, sy): the tab of a holder whose A1 is at (sx, sy) stands outside the sx edge at the sy end.
    A1 is (-1, -1)."""
    import cell
    (hx, hy, _), (px, py, _) = cell.side_mark_box(rt)
    h = (hx - SIDE_SHRINK_M, hy - SIDE_SHRINK_M)
    return {(sx, sy): (h, (sx * abs(px), sy * abs(py))) for sx in (-1, 1) for sy in (-1, 1)}


def read_side_mark(om, rt, centre, yaw):
    """v5: the A1 end of a holder with the side tab (cell.SIDE_MARK_TYPES), found at (centre, yaw modulo a half turn),
    from the fused ortho map. At each corner's tab box: the cells seen (cells more than SIDE_LOW_M below the table are
    readings that cannot be, and are dropped), their median height, and the blue share among the cells above half the
    holder's height.
    "Tab": SIDE_MIN_CELLS seen, median above SIDE_TAB_Z of the holder's height, mostly blue.
    "Bare" (the table): SIDE_BARE_MIN_CELLS seen, median below SIDE_BARE_Z of it, and at most SIDE_BARE_BLUE_MAX of
    the seen cells blue (the tab is blue on its top and its sides). The median limit is half the holder's height:
    readings of the holder's own side wall, scattered outwards along the oblique rays of the corner camera, raise the
    median of a bare box next to a 15 mm plate to about 6 mm (development). Where the tab stands, the table cannot be seen, so a few table cells inside the
    box (read 2 mm inside its edges) are enough; shadows of the D455 often leave only a few there.
    A read needs the tab at one of the two corners the half turn leaves open and the bare table at the other, and no
    side corner that looks like a tab (SIDE_MIN_CELLS seen, median at or above SIDE_BARE_Z, mostly blue). Something
    else beside the holder at a side corner (an object, edge readings) says nothing about the A1 end: the footprint
    is not square, so the side corners only guard against a tab where none should be.
    Anything else is "unread": the agent does not guess. A tab hidden (by the arm, or by a tall object in
    perspective) is not seen, so it is never taken for bare."""
    c, s = math.cos(yaw), math.sin(yaw)
    counts = {}
    for corner, ((hx, hy), (px, py)) in side_regions(rt).items():
        r = math.hypot(hx, hy) + RES
        mid = np.asarray(centre, float) + _rot2(yaw) @ np.array([px, py])
        a, b = np.clip(om.cell(mid - r), 0, N), np.clip(om.cell(mid + r) + 1, 0, N)
        ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
        wx, wy = ii * RES - HALF + RES / 2 - mid[0], jj * RES - HALF + RES / 2 - mid[1]
        lx, ly = wx * c + wy * s, -wx * s + wy * c
        inbox = (np.abs(lx) <= hx) & (np.abs(ly) <= hy)
        z = om.Z[ii, jj]
        seen = inbox & np.isfinite(z) & (z > -SIDE_LOW_M)
        high = seen & (z > rt.grid_z / 2)
        col = om.C[ii, jj].astype(float) / 255.0
        isblue = (col[..., 2] > col[..., 0] + 0.2) & (col[..., 2] > col[..., 1] + 0.1)
        blue = float(np.mean(isblue[high])) if high.any() else 0.0
        blue_all = float(np.mean(isblue[seen])) if seen.any() else 0.0
        counts[corner] = {"cells": int(inbox.sum()), "seen": int(seen.sum()), "high": int(high.sum()),
                          "median_mm": round(float(np.median(z[seen])) * 1000, 1) if seen.any() else None,
                          "blue": round(blue, 3), "blue_all": round(blue_all, 3)}
    rec = {"corners": {f"{k[0]:+d}{k[1]:+d}": v for k, v in counts.items()}, "mark": "side"}
    tab_z, bare_z = SIDE_TAB_Z * rt.grid_z * 1000, SIDE_BARE_Z * rt.grid_z * 1000

    def tab(m):
        return m["seen"] >= SIDE_MIN_CELLS and m["median_mm"] > tab_z and m["blue"] >= MARK_BLUE_MIN

    def bare(m):
        return m["seen"] >= SIDE_BARE_MIN_CELLS and m["median_mm"] < bare_z and m["blue_all"] < SIDE_BARE_BLUE_MAX
    a, b = counts[(-1, -1)], counts[(1, 1)]
    if any(m["seen"] >= SIDE_MIN_CELLS and m["median_mm"] >= bare_z and m["blue"] >= MARK_BLUE_MIN
           for m in (counts[(-1, 1)], counts[(1, -1)])):
        return {"status": "unread", "reason": "a tab-like reading at a side corner", **rec}
    ra, rb = tab(a) and bare(b), tab(b) and bare(a)
    if ra == rb:
        return {"status": "unread", "reason": "tab at both corners" if ra else "tab not confirmed", **rec}
    full = yaw if ra else yaw + math.pi
    return {"status": "ok", "yaw": round((full + math.pi) % (2 * math.pi) - math.pi, 5), "flip": not ra, **rec}


def mark_spots(rt, r):
    """v5: where a holder's mark or bare corner must be seen: for each of the four corners, (xy, radius, z0, z1)."""
    c, s_ = math.cos(r["yaw"]), math.sin(r["yaw"])
    out = []
    if rt.name in SIDE_MARK_TYPES:
        for (hx, hy), (px, py) in side_regions(rt).values():
            out.append(((r["centre"][0] + c * px - s_ * py, r["centre"][1] + s_ * px + c * py), math.hypot(hx, hy),
                        0.0, rt.grid_z))
    else:
        w, d = rt.size_xy
        for sx in (-1, 1):
            for sy in (-1, 1):
                lx, ly = sx * (w / 2 - rt.pitch / 2), sy * (d / 2 - rt.pitch / 2)
                out.append(((r["centre"][0] + c * lx - s_ * ly, r["centre"][1] + s_ * lx + c * ly), rt.pitch / 2,
                            rt.grid_z, rt.grid_z + cfg.MARK_H + 0.01))
    return out


def find_holders(om, types=None, seed=0):
    """v5: every holder in the fused ortho map. v4's region search and fit (find_racks) on the map's cells, each
    candidate checked (rack_check); candidates of different types within DUP_M of each other claim one place, and the
    one with the best check is kept (ties: the smaller size error). The plates share the 15 mm band and the finder's
    80 mm size tolerance takes either plate for the other (T034 section 14.6); their pitches differ (80 and 95 mm), so
    the wrong one fails the check (T034: 0.29 to 0.70 against 1.0)."""
    types = types or RACK_TYPES
    P, _ = om.points()
    P = P[P[:, 2] < ROBOT_ABOVE_M]
    cands = find_racks(P, types, seed)
    for r in cands:
        r["check"] = rack_check(om, types[r["type"]], r["centre"], r["yaw"])
    order = sorted(range(len(cands)), key=lambda k: (-cands[k]["check"]["ratio2"], cands[k]["size_err_m"]))
    kept = []
    for k in order:
        r = cands[k]
        if any(math.hypot(r["centre"][0] - q["centre"][0], r["centre"][1] - q["centre"][1]) < DUP_M for q in kept):
            continue
        r["alternatives"] = [{"type": q["type"], "ratio2": q["check"]["ratio2"]} for j, q in enumerate(cands)
                             if j != k and math.hypot(r["centre"][0] - q["centre"][0],
                                                      r["centre"][1] - q["centre"][1]) < DUP_M]
        kept.append(r)
    return kept


PITCH_STEP = False              # step 4, development only: the one-pitch search of locate (13.5); off
PITCH_EDGE_GAIN = 1.0           # its pose's edge score (both axes) must beat the found pose's by this
CUT_FINDER = False              # step 4: find_cut_holders off: on the T037 val scenes it added 2 holders, both right,
                                # but on the T029 tuning scenes 22, of them 3 extra (49 to 67 mm off) (13.3)


def find_cut_holders(om, views, types, known, seed=0):
    """Step 4: holders the arm cuts. find_racks drops a region whose extent misses the holder's size by more than 8 cm;
    such a region (at least 12 % of the footprint, no larger than the holder) is tried with the holder anchored at its
    visible ends, fitted (_fit), and kept only where no holder is known (DUP_M), the footprint is under the arm in every
    camera (hidden_in_all), its check reaches the under-arm floor, its weaker pitch-cue axis EDGE_ARM_MIN and the
    quarter-turn test passes (the under-arm rule of locate, which checks it again). Each: a finder record."""
    rng = np.random.default_rng(seed)
    P, _ = om.points()
    P = P[P[:, 2] < ROBOT_ABOVE_M]
    z = P[:, 2]
    tab = (np.abs(P[:, 0]) < HALF) & (np.abs(P[:, 1]) < HALF)
    out = []
    for tname, rt in types.items():
        Q = P[tab & (np.abs(z - rt.grid_z) <= BAND_M), :2]
        if len(Q) < 200:
            continue
        cell = 0.004
        n = int(2 * HALF / cell) + 1
        ij = np.floor((Q + HALF) / cell).astype(int)
        img = np.zeros((n, n), bool)
        img[ij[:, 0], ij[:, 1]] = True
        img = ndimage.binary_closing(img, iterations=3)
        lab, nlab = ndimage.label(img)
        w, d = rt.size_xy
        L, S = max(w, d), min(w, d)
        sizes = ndimage.sum(img, lab, range(1, nlab + 1))
        for k in np.nonzero(sizes >= 0.12 * w * d / cell ** 2)[0] + 1:
            pts = np.argwhere(lab == k) * cell - HALF + cell / 2
            mean = pts.mean(axis=0)
            best_area, a = None, None
            for th in np.radians(np.arange(0.0, 90.0, 1.0)):
                u = np.array([math.cos(th), math.sin(th)])
                l2 = (pts - mean) @ np.column_stack([u, [-u[1], u[0]]])
                e = l2.max(axis=0) - l2.min(axis=0)
                if best_area is None or e[0] * e[1] < best_area:
                    best_area, a = e[0] * e[1], u
            B = np.column_stack([a, [-a[1], a[0]]])
            loc = (pts - mean) @ B
            lo, hi = loc.min(axis=0), loc.max(axis=0)
            ext = hi - lo
            for full in ((L, S), (S, L)):                       # which holder side lies along a
                if ext[0] > full[0] + 0.02 or ext[1] > full[1] + 0.02:
                    continue
                if abs(ext[0] - full[0]) + abs(ext[1] - full[1]) <= 0.08:
                    continue                                    # find_racks takes this one
                opts = []
                for ax in (0, 1):
                    if ext[ax] >= full[ax] - 0.01:
                        opts.append([(lo[ax] + hi[ax]) / 2])
                    else:
                        opts.append([lo[ax] + full[ax] / 2, hi[ax] - full[ax] / 2])
                for ox in opts[0]:
                    for oy in opts[1]:
                        centre = mean + B @ np.array([ox, oy])
                        yaw0 = math.atan2(a[1], a[0]) + (0.0 if (full[0] == w) else math.pi / 2)
                        c, yaw, score, npts = _fit(rt, Q, centre, yaw0, rng)
                        if any(math.hypot(c[0] - q["centre"][0], c[1] - q["centre"][1]) < DUP_M for q in known):
                            continue
                        ch = rack_check(om, rt, c, yaw)
                        foot = [(c[0] + math.cos(yaw) * lx - math.sin(yaw) * ly, c[1] + math.sin(yaw) * lx + math.cos(yaw) * ly)
                                for lx in np.linspace(-w / 2, w / 2, 6) for ly in np.linspace(-d / 2, d / 2, 6)]
                        under = any(hidden_in_all(views, p, 0.0, rt.grid_z, rt.grid_z + 0.12) for p in foot)
                        e = edge_cue(om, rt, c, yaw)
                        e90 = edge_cue(om, rt, c, yaw + math.pi / 2)
                        floor = max(type_floor(types, tname), CHECK_FLOOR_ARM_TYPE.get(tname, CHECK_FLOOR_ARM))
                        out.append({"type": tname, "centre": [float(c[0]), float(c[1])], "yaw": float(yaw),
                                    "ratio2": ch["ratio2"], "under_arm": under, "edge_min": e["min_axis"],
                                    "e": e["x"] + e["y"], "e90": e90["x"] + e90["y"],
                                    "ok": under and ch["ratio2"] >= floor and e["min_axis"] >= EDGE_ARM_MIN
                                          and e90["x"] + e90["y"] < e["x"] + e["y"] + TURN_MARGIN})
    # one per place: the best check
    out.sort(key=lambda r: -r["ratio2"])
    kept = []
    for r in out:
        if not any(math.hypot(r["centre"][0] - q["centre"][0], r["centre"][1] - q["centre"][1]) < DUP_M for q in kept):
            kept.append(r)
    return kept


def drop_flying(depth):
    """v5: no depth for a reading between the two sides of a depth step (the stereo window mixes them: "flying"
    pixels, docs/T032-d455-model.md section 6). A step: the 3 x 3 neighbourhood spans more than FLYING_STEP_M; a mixed
    reading lies farther than FLYING_MID of the span from both its nearest and its farthest neighbour."""
    fin = np.isfinite(depth)
    dmax = ndimage.maximum_filter(np.where(fin, depth, -np.inf), 3)
    dmin = ndimage.minimum_filter(np.where(fin, depth, np.inf), 3)
    span = dmax - dmin
    with np.errstate(invalid="ignore"):
        mid = fin & (span > FLYING_STEP_M) & (depth > dmin + FLYING_MID * span) & (depth < dmax - FLYING_MID * span)
    out = depth.copy()
    out[mid] = np.nan
    return out


def depth_sigma(calib, depth):
    """v5: the camera's depth noise at each pixel from its specification (sigma_z = z^2 s / (f B)); 0 for a view
    marked ideal."""
    return (depth.astype(np.float64) ** 2 * NOISE_SUBPIXEL_PX / (calib.f * STEREO_BASELINE_M)).astype(np.float32)


def views_points(views, prep=None):
    """v5: each view's points in the table frame (its own calibration; flying readings dropped; the robot masked;
    levelled as v4), its colours and each point's depth noise. A view with "ideal": True has no noise."""
    parts = []
    for v in views:
        depth = drop_flying(v["depth"]) if FLYING and not v.get("ideal") else v["depth"]
        P = v["calib"].points(depth).reshape(-1, 3)
        if v.get("mask") is not None:
            P[v["mask"].reshape(-1)] = np.nan
        coef = (0.0, 0.0, 0.0)
        if LEVEL:
            P, coef = level(P)
        if prep is not None:                # step 4: what fill_views reuses (the depth used, the levelling plane)
            prep.append((depth, coef))
        # a view averaged over K frames (the table map's reference) has less of the temporal part of the noise:
        # "noise_scale" (1 for one frame)
        sig = (np.zeros(len(P), np.float32) if v.get("ideal")
               else depth_sigma(v["calib"], v["depth"]).reshape(-1) * float(v.get("noise_scale", 1.0)))
        parts.append((P, v["rgb"], sig))
    return parts


FILL_DEFAULT_M = 0.045          # above the holder's base, when the hole shows nothing high (a cryovial's top: 48 mm)
FILL_COLOUR = False             # step 4: a slot crop's cells without a height take the overhead camera's colour
                                # along the cell's ray at the hole's height (docs/T037-ai-agent-v5.md 13.2)


def fill_views(views, prep):
    """Step 4: what the slot crops' colour fill needs from the overhead camera (the first view): its calibration,
    colour image, the pixels without depth (robot masked out), and the levelling plane of its points (prep: the
    first view's (depth used, plane) from views_points)."""
    v = views[0]
    depth, coef = prep[0]
    miss = ~np.isfinite(depth)
    if v.get("mask") is not None:
        miss &= ~v["mask"]
    return {"calib": v["calib"], "rgb": v["rgb"], "miss": miss, "coef": coef}


def ortho_map(views, mode="first", smooth=None):
    """The fused ortho map of one look (FusedOrtho of views_points), with the slot crops' colour fill (fill_views)
    when FILL_COLOUR is on: what the look, the dataset and the evaluation build."""
    prep = []
    om = FusedOrtho(views_points(views, prep), mode, SMOOTH if smooth is None else smooth)
    if FILL_COLOUR:
        om.fill = fill_views(views, prep)
    return om


def ray_colour(fv, wx, wy, z):
    """The overhead camera's colour at world points (wx, wy) at height z above the levelled table, where that pixel
    has no depth (else: not filled). Returns (colour [..., 3] uint8, filled bool)."""
    cal = fv["calib"]
    a, b, c = fv["coef"]
    P = np.stack([wx, wy, z + a * wx + b * wy + c], axis=-1).reshape(-1, 3)
    q = (P - cal.pos) @ cal.rot
    u = np.round(cal.cx + cal.f * q[:, 0] / -q[:, 2]).astype(int)
    v = np.round(cal.cy - cal.f * q[:, 1] / -q[:, 2]).astype(int)
    ok = (u >= 0) & (u < cal.w) & (v >= 0) & (v < cal.h) & (q[:, 2] < 0)
    ok[ok] = fv["miss"][v[ok], u[ok]]
    col = np.zeros((len(P), 3), np.uint8)
    col[ok] = fv["rgb"][v[ok], u[ok]]
    return col.reshape(wx.shape + (3,)), ok.reshape(wx.shape)


def hidden_in_all(views, centre, radius, z0, z1):
    """v5: hidden from every view that has a robot mask (hidden_by_mask per view); a view without a mask hides nothing."""
    masked = [v for v in views if v.get("mask") is not None]
    return bool(masked) and all(hidden_by_mask(v["mask"], v["calib"], centre, radius, z0, z1) for v in masked)


def locate(views, mode="first", smooth=SMOOTH, types=None, om=None):
    """v5, step 1: the fused ortho map and the holders of one look. views: [{"calib", "depth", "rgb", "mask"
    (RobotMask.mask of that view, or None)}], the overhead camera first. Each holder: found, checked (second search
    as v4), its mark read (the L on the cells for the tube racks, the side tab for the new holders); a mark spot (a
    corner or tab box) the arm hides in every view makes the read "unread". Returns (om, holders)."""
    types = types or RACK_TYPES
    if om is None:
        om = ortho_map(views, mode, smooth)
    racks = find_holders(om, types)
    if CUT_FINDER and any(v.get("mask") is not None for v in views):
        # step 4: holders the arm cuts (find_cut_holders), only those that pass the under-arm rule; checked again below
        for c in find_cut_holders(om, views, types, racks):
            if c["ok"]:
                racks.append({"type": c["type"], "centre": list(c["centre"]), "yaw": c["yaw"],
                              "check": rack_check(om, types[c["type"]], c["centre"], c["yaw"]), "size_err_m": None,
                              "alternatives": [], "cut": True})
    Pm, Cm = om.points()
    sel = Pm[:, 2] < ROBOT_ABOVE_M
    Pm, Cm = Pm[sel], Cm[sel]
    single = {}                             # step 6: one camera's own map, built when a holder needs it
    for r in racks:
        rt = types[r["type"]]
        w, d = rt.size_xy
        foot = [(r["centre"][0] + math.cos(r["yaw"]) * lx - math.sin(r["yaw"]) * ly,
                 r["centre"][1] + math.sin(r["yaw"]) * lx + math.cos(r["yaw"]) * ly)
                for lx in np.linspace(-w / 2, w / 2, 6) for ly in np.linspace(-d / 2, d / 2, 6)]
        r["under_arm"] = any(hidden_in_all(views, p, 0.0, rt.grid_z, rt.grid_z + 0.12) for p in foot)
        masked = [v for v in views if v.get("mask") is not None]
        shares = [float(np.mean([hidden_by_mask(v["mask"], v["calib"], p, 0.0, rt.grid_z, rt.grid_z + 0.12)
                                 for p in foot])) for v in masked]
        r["hidden_share"] = round(max(shares, default=0.0), 3)
        omr = om                            # the map this holder is checked on
        if HIDDEN_ONE_MAX is not None and r["hidden_share"] >= HIDDEN_ONE_MAX and not r["under_arm"]:
            clear = [v for v, sh in zip(masked, shares) if sh == 0.0]
            if OTHER_CAMERA and clear:
                # step 6: half hidden in one camera, whole in another: checked (search, agree and every gate) on
                # that camera's own map only, never on the fused map where the hidden camera's border misleads
                if id(clear[0]) not in single:
                    single[id(clear[0])] = FusedOrtho(views_points([clear[0]]), mode, smooth)
                omr = single[id(clear[0])]
                r["other_camera"] = clear[0].get("name", masked.index(clear[0]))
            else:
                r["under_arm"] = True       # step 5: mostly hidden in one camera counts as under the arm
        floor = type_floor(types, r["type"])
        if CHECK_MODE == "ratio":           # v4's rule (CHECK_MIN), for comparison
            r["checked"] = (not RACK_CHECK) or r["check"]["ratio2"] >= CHECK_MIN
            if RACK_CHECK and REFIT and not r["checked"] and not r["under_arm"]:
                c2, y2, ch2 = rack_refit(omr, rt, r["centre"], r["yaw"])
                r["refit"] = {"from": {"centre": r["centre"], "yaw": r["yaw"], "check": r["check"]},
                              "centre": c2, "yaw": y2, "check": ch2, "accepted": ch2["ratio2"] >= CHECK_MIN}
                if ch2["ratio2"] >= CHECK_MIN:
                    r.update(centre=c2, yaw=y2, check=ch2, checked=True)
        elif r["under_arm"] and not UNDER_ARM_CONFIRM:
            # step 5: a holder under the arm is not confirmed this look (no search; its found pose alone confirmed a
            # 50 mL rack 14 mm off on the T029 arm condition): undecided, checked again when clear (the table map)
            r["checked"] = False
        elif r["under_arm"]:                # no search under the arm (v4's reason): the found pose's own check
            r["checked"] = r["check"]["ratio2"] >= max(floor, CHECK_FLOOR_ARM_TYPE.get(r["type"], CHECK_FLOOR_ARM))
            if r["checked"] and EDGE_ARM_MIN:   # and its ends (step 3): a pose one pitch off fails one end outright
                r["checked"] = edge_cue(omr, rt, r["centre"], r["yaw"])["min_axis"] >= EDGE_ARM_MIN
        else:
            # v5 "agree": the search of rack_refit always runs; the holder is checked when the best pose it finds lies
            # within CHECK_AGREE_M and CHECK_AGREE_DEG of the finder's pose and its check reaches the type's floor.
            # Under the D455 the check's ratio no longer separates a pose 8 mm off from the right one, but the
            # search's best pose still lies within about 4 mm of the right one (development, docs/T037-ai-agent-v5.md)
            c2, y2, ch2 = rack_refit(omr, rt, r["centre"], r["yaw"])
            moved = math.hypot(c2[0] - r["centre"][0], c2[1] - r["centre"][1])
            turned = abs(math.degrees((y2 - r["yaw"] + math.pi / 2) % math.pi - math.pi / 2))
            ok = moved <= CHECK_AGREE_M + 1e-9 and turned <= agree_deg(rt.name) + 1e-6 and ch2["ratio2"] >= floor
            second = None
            if (AGREE_SECOND and not ok and moved <= REFIT_SPAN_M + 0.005 + 1e-9
                    and (SECOND_T037 or types is not RACK_TYPES)):
                # the finder's pose was off (under strong depth noise its fit lands 8 to 13 mm away): search again from
                # the pose the search found; the holder is checked if that second search agrees with it
                c3, y3, ch3 = rack_refit(omr, rt, c2, y2)
                moved3 = math.hypot(c3[0] - c2[0], c3[1] - c2[1])
                turned3 = abs(math.degrees((y3 - y2 + math.pi / 2) % math.pi - math.pi / 2))
                ok = moved3 <= CHECK_AGREE_M + 1e-9 and turned3 <= agree_deg(rt.name) + 1e-6 and ch3["ratio2"] >= floor
                rounds = 0
                while (not ok and rounds < AGREE_TURN_ROUNDS and moved3 <= CHECK_AGREE_M + 1e-9
                       and turned3 >= REFIT_SPAN_DEG + 1.0 - 1e-6 and ch3["ratio2"] >= floor):
                    # step 4: the search still turning at the end of its span (the finder's yaw more than a search's
                    # reach off: a 250 mL plate 7 deg off under T029 depth noise), searched again from its last pose;
                    # the last search must agree with its start as before
                    rounds += 1
                    c4, y4 = c3, y3
                    c3, y3, ch3 = rack_refit(omr, rt, c4, y4)
                    moved3 = math.hypot(c3[0] - c4[0], c3[1] - c4[1])
                    turned3 = abs(math.degrees((y3 - y4 + math.pi / 2) % math.pi - math.pi / 2))
                    ok = (moved3 <= CHECK_AGREE_M + 1e-9 and turned3 <= agree_deg(rt.name) + 1e-6
                          and ch3["ratio2"] >= floor)
                second = {"moved_mm": round(moved3 * 1000, 2), "turned_deg": round(turned3, 3), "accepted": ok,
                          **({"turn_rounds": rounds} if rounds else {})}
                if ok and EDGE_GATE:
                    # step 3: a second search may land one pitch (or half a pitch) off on a full rack, where the caps
                    # fill the holes and the grid fits a shifted pose; the footprint's ends decide between the
                    # finder's pose and the searched one (edge_cue on the same map: its noise affects both)
                    e = edge_cue(omr, rt, c3, y3)
                    e0 = edge_cue(omr, rt, r["centre"], r["yaw"])
                    second["edges"], second["edges_found"] = e, e0
                    ok = e["x"] + e["y"] >= e0["x"] + e0["y"] + EDGE_GAIN
                    if ok and SECOND_EDGE_MIN:
                        # step 5: and both ends of the searched pose seen where they should be (a 50 mL rack one pitch
                        # off was confirmed with its weaker axis at 1.57; docs/T037-ai-agent-v5.md 15)
                        ok = e["min_axis"] >= SECOND_EDGE_MIN
                    second["accepted"] = ok
                if ok:
                    c2, y2, ch2 = c3, y3, ch3
            pitch_step = None
            if PITCH_STEP and not ok:
                # step 4 (the Table Map's note: an empty 50 mL rack found one pitch off): search again from the found
                # pose moved one pitch along each axis; a pose that agrees with itself, reaches the floor and fits the
                # footprint's ends clearly better than the found pose (PITCH_EDGE_GAIN) is taken
                e0 = edge_cue(omr, rt, r["centre"], r["yaw"])
                best = None
                cs, sn = math.cos(r["yaw"]), math.sin(r["yaw"])
                for dx, dy in ((rt.pitch, 0.0), (-rt.pitch, 0.0), (0.0, rt.pitch), (0.0, -rt.pitch)):
                    ct = np.array([r["centre"][0] + cs * dx - sn * dy, r["centre"][1] + sn * dx + cs * dy])
                    c3, y3, ch3 = rack_refit(omr, rt, ct, r["yaw"])
                    m3 = math.hypot(c3[0] - ct[0], c3[1] - ct[1])
                    t3 = abs(math.degrees((y3 - r["yaw"] + math.pi / 2) % math.pi - math.pi / 2))
                    if m3 > CHECK_AGREE_M + 1e-9 or t3 > agree_deg(rt.name) + 1e-6 or ch3["ratio2"] < floor:
                        continue
                    e3 = edge_cue(omr, rt, c3, y3)
                    gain = e3["x"] + e3["y"] - e0["x"] - e0["y"]
                    if gain >= PITCH_EDGE_GAIN and (best is None or gain > best[0]):
                        best = (gain, c3, y3, ch3)
                if best is not None:
                    ok = True
                    c2, y2, ch2 = best[1], best[2], best[3]
                    pitch_step = {"gain": round(best[0], 3)}
            r["refit"] = {"from": {"centre": r["centre"], "yaw": r["yaw"], "check": r["check"]}, "centre": c2,
                          "yaw": y2, "check": ch2, "moved_mm": round(moved * 1000, 2), "turned_deg": round(turned, 3),
                          "accepted": ok, **({"second": second} if second else {}),
                          **({"pitch_step": pitch_step} if pitch_step else {})}
            r["checked"] = ok
            if ok:
                r.update(centre=c2, yaw=y2, check=ch2)
        if TURN_GATE and r["checked"] and CHECK_MODE != "ratio":
            # step 4: the pose turned by a quarter turn must not fit the footprint's ends clearly better (a 50 mL rack
            # confirmed 90 deg off, ratio 0.69, on the T029 set; docs/T037-ai-agent-v5.md 13.1)
            e = edge_cue(omr, rt, r["centre"], r["yaw"])
            e90 = edge_cue(omr, rt, r["centre"], r["yaw"] + math.pi / 2)
            r["turn90"] = {"edges": e["x"] + e["y"], "edges_90": e90["x"] + e90["y"]}
            if e90["x"] + e90["y"] >= e["x"] + e["y"] + TURN_MARGIN:
                r["checked"] = False
                r["turn90"]["refused"] = True
        if PITCH_GATE and r["checked"] and CHECK_MODE != "ratio":
            # step 5: the pose moved one pitch along either axis of the holder must not fit the footprint's ends
            # better (a holder confirmed one pitch off has its true pose as such a neighbour)
            e = edge_cue(omr, rt, r["centre"], r["yaw"])
            cs, sn = math.cos(r["yaw"]), math.sin(r["yaw"])
            nb = []
            for dx, dy in ((rt.pitch, 0.0), (-rt.pitch, 0.0), (0.0, rt.pitch), (0.0, -rt.pitch)):
                en = edge_cue(omr, rt, [r["centre"][0] + cs * dx - sn * dy, r["centre"][1] + sn * dx + cs * dy], r["yaw"])
                nb.append(en["x"] + en["y"])
            r["pitch_nb"] = {"edges": round(e["x"] + e["y"], 3), "edges_nb_max": round(max(nb), 3)}
            via_second = bool(((r.get("refit") or {}).get("second") or {}).get("accepted"))
            if max(nb) >= e["x"] + e["y"] + (PITCH_GAIN_SECOND if via_second else PITCH_GAIN):
                r["checked"] = False
                r["pitch_nb"]["refused"] = True
        if r["checked"] and omr is not om and r["check"]["hits"] < OTHER_MIN_HITS:
            # step 6: on one camera's own map a holder needs enough of its grid seen (an SBS rack seen from the corner
            # camera on 49 cells was confirmed 17.7 mm off)
            r["checked"] = False
            r["other_refused"] = r["check"]["hits"]
        if SUBCELL_FIT and r["checked"] and getattr(om, "parts", None):
            fine = subcell_fit(om.parts, rt, r["centre"], r["yaw"])
            if fine is not None:
                r["coarse"] = {"centre": r["centre"], "yaw": r["yaw"]}
                r["centre"], r["yaw"] = fine
        if EDGE_RECORD:
            r["edges"] = edge_cue(om, rt, r["centre"], r["yaw"])
        if rt.name in SIDE_MARK_TYPES:
            r["mark"] = read_side_mark(om, rt, r["centre"], r["yaw"])
        else:
            r["mark"] = read_mark(Pm, Cm, rt, r["centre"], r["yaw"])
        if r["mark"]["status"] == "ok" and any(hidden_in_all(views, *sp) for sp in mark_spots(rt, r)):
            r["mark"] = {"status": "unread", "reason": "a corner hidden by the arm"}
        r["yaw_full"] = r["mark"]["yaw"] if r["mark"]["status"] == "ok" else r["yaw"]
        r["orientation"] = "read" if r["mark"]["status"] == "ok" else "unread"
    return om, racks


def slot_centres(rt, centre, yaw):
    """Slot centres in the world for a rack whose A1 corner is at local (-x, -y) under this yaw: {(i, j): xy}."""
    R = _rot2(yaw)
    out = {}
    for i in range(rt.nx):
        for j in range(rt.ny):
            lx = (i - (rt.nx - 1) / 2) * rt.pitch
            ly = (j - (rt.ny - 1) / 2) * rt.pitch
            out[(i, j)] = np.asarray(centre, float) + R @ np.array([lx, ly])
    return out


# --- proposals and crops ---------------------------------------------------------------------------------------
N_FEAT = 6
N_CH = 7                    # v5: height, valid, r, g, b, mask, corner-camera cells
HOLE_TOP_Q = 90             # v5: a slot's measured top: this percentile of the hole's seen cells


def _features(zv, cells_xy, floor):
    """Size measurements of a proposal's high cells: max height, 90th percentile, length, width (principal axes),
    area; scaled to about 1."""
    hi = zv > floor
    if hi.sum() < 3:
        return np.zeros(N_FEAT, np.float32), 0.0
    z, xy = zv[hi], cells_xy[hi]
    c = xy - xy.mean(axis=0)
    ev, evec = np.linalg.eigh(c.T @ c / len(c))
    ax = evec[:, 1]
    ang = math.atan2(ax[1], ax[0])
    proj = c @ evec
    ext = proj.max(axis=0) - proj.min(axis=0) + RES
    return np.array([z.max() / 0.2, np.percentile(z, 90) / 0.2, ext[1] / 0.2, ext[0] / 0.2,
                     hi.sum() * RES * RES / 0.01, (z.max() - floor) / 0.2], np.float32), ang


def make_crop(om, centre, yaw, member, z_fill=None):
    """N_CH x CROP x CROP: height, valid, r, g, b (inside the proposal), the proposal's mask, and (v5) the valid cells
    the corner camera gave (a single-camera map: none)."""
    i, j, ok, wx, wy = om.sample(centre, yaw)
    zc = om.Z[i, j]
    m = member(i, j) & ok
    valid = np.isfinite(zc) & m
    x = np.zeros((N_CH, CROP, CROP), np.float32)
    x[0] = np.where(valid, zc / 0.2, 0.0)
    x[1] = valid
    col = om.C[i, j].astype(np.float32) / 255.0
    x[2:5] = np.where(valid[None], col.transpose(2, 0, 1), 0.0)
    fv = getattr(om, "fill", None)
    if fv is not None and z_fill is not None:      # step 4: colour where the height is missing (ray_colour)
        col, f = ray_colour(fv, wx, wy, z_fill)
        f &= m & ~valid
        x[2:5] = np.where(f[None], col.astype(np.float32).transpose(2, 0, 1) / 255.0, x[2:5])
    x[5] = m
    cam = getattr(om, "cam", None)
    if cam is not None:
        x[6] = valid & (cam[i, j] > 0)
    return x


def slot_used(rt, r, i, j):
    """Whether the holder uses position (i, j): True, False, or None (unknown) when its mark was not read and a half
    turn would swap used and unused positions (the SBS rack's rows: A and C become D and B). Then the position's
    object is not judged by the unused-position rule (development: two half-turned SBS racks with unread marks made
    15 false alarms in 150 test scenes, every vial in a used row called unused)."""
    if not hasattr(rt, "used"):
        return True
    u = bool(rt.used(i, j))
    if (r.get("mark") or {}).get("status") != "ok" and u != bool(rt.used(rt.nx - 1 - i, rt.ny - 1 - j)):
        return None
    return u


def proposals(om, racks, types=None):
    """Slot proposals for each rack found (every position, used or not), then free proposals. Each: kind, where, crop,
    features, centre."""
    types = types or RACK_TYPES
    out = []
    # v5: a cell is above the table when it is FREE_ABOVE_M and FREE_SIGMA_K of its camera's noise above it (the D455's
    # single-frame noise otherwise makes hundreds of small groups per look)
    sig = getattr(om, "sig", None)
    above = FREE_ABOVE_M if sig is None or not FREE_SIGMA_K else np.maximum(FREE_ABOVE_M, FREE_SIGMA_K * sig)
    free = np.isfinite(om.Z) & (om.Z > above) & (om.Z < ROBOT_ABOVE_M)
    ii, jj = np.meshgrid(np.arange(N), np.arange(N), indexing="ij")
    wx, wy = ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2
    free &= np.hypot(wx, wy) > ROBOT_BASE_R
    for ri, r in enumerate(racks):
        rt = types[r["type"]]
        w, d = rt.size_xy
        loc_x = (wx - r["centre"][0]) * math.cos(r["yaw"]) + (wy - r["centre"][1]) * math.sin(r["yaw"])
        loc_y = -(wx - r["centre"][0]) * math.sin(r["yaw"]) + (wy - r["centre"][1]) * math.cos(r["yaw"])
        m = RACK_MARGIN_M + (REFIT_SPAN_M if r.get("checked") is False else 0.0)
        free &= ~((np.abs(loc_x) < w / 2 + m) & (np.abs(loc_y) < d / 2 + m))
        if r.get("checked") is False:
            continue        # T029: a rack not where it was placed: its slots are not looked at (its footprint stays out
                            # of the free proposals, so its contents are not taken for objects on the table)
        rad = rt.pitch / 2 - 0.001
        yaw_slots = r.get("yaw_full", r["yaw"])
        for (si, sj), c in slot_centres(rt, r["centre"], yaw_slots).items():
            def member(i, j, c=c):
                return np.hypot(i * RES - HALF + RES / 2 - c[0], j * RES - HALF + RES / 2 - c[1]) <= rad
            a = om.cell(c - rad)
            b = om.cell(c + rad) + 1
            sub = (slice(max(a[0], 0), min(b[0], N)), slice(max(a[1], 0), min(b[1], N)))
            msk = member(ii[sub], jj[sub]) & np.isfinite(om.Z[sub])
            zv = om.Z[sub][msk]
            cxy = np.column_stack([wx[sub][msk], wy[sub][msk]])
            feat, _ = _features(zv, cxy, rt.base_t + 0.008)
            # the hole itself (inside the bars): how much of it the camera sees, and how many cells stand above the
            # rack's base (an object; an empty hole shows only the base)
            cs, sn = math.cos(yaw_slots), math.sin(yaw_slots)
            lx = (wx[sub] - c[0]) * cs + (wy[sub] - c[1]) * sn
            ly = -(wx[sub] - c[0]) * sn + (wy[sub] - c[1]) * cs
            hole = (np.abs(lx) < rt.hole / 2 - 0.001) & (np.abs(ly) < rt.hole / 2 - 0.001)
            seen = hole & np.isfinite(om.Z[sub])
            high = seen & (om.Z[sub] > rt.base_t + EMPTY_ABOVE_M)
            hole_top = float(np.percentile(om.Z[sub][seen], HOLE_TOP_Q)) if seen.any() else 0.0
            # the fill's height: what the hole shows, else the height of a short item's top in it
            z_fill = float(np.median(om.Z[sub][high])) if high.any() else rt.base_t + FILL_DEFAULT_M
            x = make_crop(om, c, yaw_slots, member, z_fill)
            out.append({"kind": "slot", "rack": ri, "slot": [si, sj], "centre": [float(c[0]), float(c[1])],
                        "crop": x, "feat": feat, "hole_seen": float(seen.sum() / max(hole.sum(), 1)),
                        "hole_high": int(high.sum()), "used": slot_used(rt, r, si, sj),
                        "hole_top": hole_top})
    # One object can show as several groups (a lying tube's thin tip apart from its body): groups closer than
    # GROUP_M are one proposal (objects on the table are farther apart than that in every scene drawn).
    free &= np.isfinite(om.Z)
    grp, nlab = ndimage.label(ndimage.binary_dilation(free, iterations=int(GROUP_M / RES)), structure=np.ones((3, 3)))
    lab = np.where(free, grp, 0)
    if nlab:
        objs = ndimage.find_objects(lab)
        for k, sl in enumerate(objs, 1):
            msk = lab[sl] == k
            zv = om.Z[sl][msk]
            if msk.sum() < FREE_MIN_CELLS and not (FREE_TALL_M and msk.sum() >= FREE_TALL_MIN_CELLS
                                                   and np.percentile(zv, 90) >= FREE_TALL_M):
                continue
            if msk.sum() < FREE_SMALL_CELLS and sig is not None and FREE_SMALL_SIGMA_K:
                sv = sig[sl][msk]
                zs = np.where(sv > 0, zv / np.where(sv > 0, sv, 1.0), np.inf)
                if np.percentile(zs, 90) < FREE_SMALL_SIGMA_K:
                    continue
            cxy = np.column_stack([wx[sl][msk], wy[sl][msk]])
            feat, ang = _features(zv, cxy, FREE_ABOVE_M)
            centre = cxy.mean(axis=0)

            def member(i, j, k=k):
                return lab[i, j] == k
            x = make_crop(om, centre, ang, member)
            out.append({"kind": "free", "label_id": k, "centre": [float(centre[0]), float(centre[1])],
                        "yaw": ang, "crop": x, "feat": feat, "cells": int(msk.sum()),
                        "bbox": [sl[0].start, sl[0].stop, sl[1].start, sl[1].stop]})
    return out, lab


# --- the network -----------------------------------------------------------------------------------------------
def build_net(arch="idnet"):
    """arch "idnet": v5's small CNN (as v4's); "resnet18": D83's pretrained track (build_resnet18)."""
    if arch == "resnet18":
        return build_resnet18()
    import torch
    from torch import nn

    class IdNet(nn.Module):
        """A small CNN on the N_CH-channel crop plus the size measurements; heads: class (7) and pose (standing,
        lying)."""

        def __init__(self):
            super().__init__()

            def block(i, o):
                return nn.Sequential(nn.Conv2d(i, o, 3, padding=1), nn.BatchNorm2d(o), nn.ReLU(),
                                     nn.Conv2d(o, o, 3, padding=1), nn.BatchNorm2d(o), nn.ReLU(), nn.MaxPool2d(2))
            self.conv = nn.Sequential(block(N_CH, 16), block(16, 32), block(32, 48), block(48, 64))   # 64 -> 4
            self.feat = nn.Sequential(nn.Linear(N_FEAT, 32), nn.ReLU())
            self.head = nn.Sequential(nn.Linear(64 * 2 + 32, 96), nn.ReLU(), nn.Dropout(0.2))
            self.cls = nn.Linear(96, len(lw.CLASSES))
            self.pose = nn.Linear(96, 2)

        def forward(self, x, f):
            h = self.conv(x)
            h = torch.cat([h.mean(dim=(2, 3)), h.amax(dim=(2, 3)), self.feat(f)], dim=1)
            h = self.head(h)
            return self.cls(h), self.pose(h)
    return IdNet()


IMAGENET_MEAN, IMAGENET_STD = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


def build_resnet18():
    """D83 (v5b): ResNet-18 written in plain torch (no torchvision), the layer names of the torchvision release so
    that its ImageNet weights load by key (load_imagenet). Input: the N_CH-channel crop (the colour channels 2 to 4
    normalised as ImageNet's) and the size measurements; heads as IdNet's (class, pose). The crop stays 64 x 64
    (stem and max pool: 16 x 16 into layer1, 2 x 2 out of layer4)."""
    import torch
    from torch import nn

    class BasicBlock(nn.Module):
        def __init__(self, i, o, stride):
            super().__init__()
            self.conv1 = nn.Conv2d(i, o, 3, stride, 1, bias=False)
            self.bn1 = nn.BatchNorm2d(o)
            self.relu = nn.ReLU(inplace=True)
            self.conv2 = nn.Conv2d(o, o, 3, 1, 1, bias=False)
            self.bn2 = nn.BatchNorm2d(o)
            self.downsample = (nn.Sequential(nn.Conv2d(i, o, 1, stride, bias=False), nn.BatchNorm2d(o))
                               if stride != 1 or i != o else None)

        def forward(self, x):
            idt = x if self.downsample is None else self.downsample(x)
            h = self.relu(self.bn1(self.conv1(x)))
            return self.relu(self.bn2(self.conv2(h)) + idt)

    class IdResNet(nn.Module):
        arch = "resnet18"

        def __init__(self):
            super().__init__()
            self.conv1 = nn.Conv2d(N_CH, 64, 7, 2, 3, bias=False)
            self.bn1 = nn.BatchNorm2d(64)
            self.relu = nn.ReLU(inplace=True)
            self.maxpool = nn.MaxPool2d(3, 2, 1)
            chans, layers = 64, []
            for k, o in enumerate((64, 128, 256, 512)):
                st = 1 if k == 0 else 2
                layers.append(nn.Sequential(BasicBlock(chans, o, st), BasicBlock(o, o, 1)))
                chans = o
            self.layer1, self.layer2, self.layer3, self.layer4 = layers
            self.feat = nn.Sequential(nn.Linear(N_FEAT, 32), nn.ReLU())
            self.head = nn.Sequential(nn.Linear(512 * 2 + 32, 128), nn.ReLU(), nn.Dropout(0.2))
            self.cls = nn.Linear(128, len(lw.CLASSES))
            self.pose = nn.Linear(128, 2)
            self.register_buffer("mean", torch.tensor(IMAGENET_MEAN).view(1, 3, 1, 1))
            self.register_buffer("std", torch.tensor(IMAGENET_STD).view(1, 3, 1, 1))

        def forward(self, x, f):
            x = torch.cat([x[:, :2], (x[:, 2:5] - self.mean) / self.std, x[:, 5:]], dim=1)
            h = self.maxpool(self.relu(self.bn1(self.conv1(x))))
            h = self.layer4(self.layer3(self.layer2(self.layer1(h))))
            h = torch.cat([h.mean(dim=(2, 3)), h.amax(dim=(2, 3)), self.feat(f)], dim=1)
            h = self.head(h)
            return self.cls(h), self.pose(h)
    return IdResNet()


def load_imagenet(net, path):
    """The torchvision ResNet-18 ImageNet state dict into build_resnet18's net, by key name (fc dropped). The first
    convolution: the RGB filters on the colour channels (2 to 4), their mean on every other channel (D83). Returns
    the keys loaded."""
    import torch
    sd = torch.load(path, map_location="cpu")
    own = net.state_dict()
    loaded = []
    for k, v in sd.items():
        if k.startswith("fc."):
            continue
        if k == "conv1.weight":
            w = torch.empty_like(own[k])
            w[:, 2:5] = v
            m = v.mean(dim=1)
            for c in range(N_CH):
                if c not in (2, 3, 4):
                    w[:, c] = m
            v = w
        if k in own and own[k].shape == v.shape:
            own[k] = v
            loaded.append(k)
    net.load_state_dict(own)
    return loaded


# --- out of place ----------------------------------------------------------------------------------------------
def body_od(it):
    """The widest part that enters a hole (a tube's cap stays above the rack)."""
    return 2 * max(q[2] for q in it.parts if q[3] != "cap") if any(q[3] == "cap" for q in it.parts) else it.od


def expected_top(p, rt=None):
    """The height of the top of an object of the proposal's class where it is: standing in a slot (on the rack's
    base), standing on the table, or lying on the table (its widest part)."""
    it = ITEMS[p["class"]]
    if p["kind"] == "slot":
        return rt.base_t + 0.0005 + it.length
    return it.length if p.get("pose") == "standing" else it.od


def implausible(p, rack_types, types=None):
    """Why the class cannot be right, from fixed geometry only (None: plausible)."""
    it = ITEMS[p["class"]]
    rt = (types or RACK_TYPES)[rack_types[p["rack"]]] if p["kind"] == "slot" else None
    if rt is not None and body_od(it) > rt.hole:
        return f"a {p['class']} does not fit a {rt.name} hole"
    h = expected_top(p, rt)
    # the top measured inside the hole for a slot (the slot's disc reaches the A1 mark, 15 mm above the grid: with the
    # disc, every short object in slot A1 was "unidentified" in development), the proposal's top on the table
    top = p["hole_top"] if p["kind"] == "slot" else float(p["feat"][0]) * 0.2
    if not (h - PLAUSIBLE_LO_M - PLAUSIBLE_REL * h <= top <= h + PLAUSIBLE_HI_M + PLAUSIBLE_REL * h):
        return f"top at {top * 1000:.0f} mm, a {p['class']} there would be at {h * 1000:.0f} mm"
    return None


def judge(p, racks, expects=None):
    """The fixed rules on one classified proposal: (out_of_place, reason). v5: an object in a position its holder
    leaves unused is out of place."""
    c = p["class"]
    if c == "none":
        return False, None
    if p["conf"] < CONF_MIN:
        where = (f"{racks[p['rack']]['type']} slot {p['slot']}" if p["kind"] == "slot"
                 else f"the table at ({p['centre'][0]:.2f}, {p['centre'][1]:.2f}) m")
        return True, f"unidentified object in {where}"
    if c == "other":
        return True, "unexpected object" + (" in a rack slot" if p["kind"] == "slot" else " on the table")
    if p["kind"] == "free":
        return True, (LYING_REASON if c == LYING_CLASS else f"{c} {p['pose']} on the table")
    if p.get("used", True) is False:
        return True, f"{c} in an unused position of a {racks[p['rack']]['type']}"
    expected = (expects or RACK_EXPECTS)[racks[p["rack"]]["type"]]
    if c != expected:
        return True, f"{c} in a {expected} slot"
    return False, None


class RobotMask:
    """Where the robot is in the camera's image, from the robot's own joint readings and its model (the controller's
    knowledge, as the planner's): each robot geom placed by forward kinematics on a private copy of the model,
    projected, and filled as its convex outline. Nothing of the simulator's state but the robot's joints is read."""

    def __init__(self, model):
        import mujoco
        from scipy.spatial import ConvexHull
        self.mujoco, self.hull = mujoco, ConvexHull
        self.m = model
        self.d = mujoco.MjData(model)
        root = model.body_rootid[model.jnt_bodyid[model.joint(cfg.ARM_JOINTS[0]).id]]
        self.bodies = {b for b in range(model.nbody) if model.body_rootid[b] == root and b != 0}
        self.geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] in self.bodies]
        self.joints = [j for j in range(model.njnt) if model.jnt_bodyid[j] in self.bodies]
        self.local = {}
        G = mujoco.mjtGeom
        for g in self.geoms:
            t, sz = model.geom_type[g], model.geom_size[g]
            if t == G.mjGEOM_MESH:
                mid = model.geom_dataid[g]
                a, n = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
                v = model.mesh_vert[a:a + n].astype(float)
                if len(v) > 400:
                    v = v[np.linspace(0, len(v) - 1, 400).astype(int)]
                self.local[g] = np.vstack([v, v.min(axis=0), v.max(axis=0)])
            else:
                hx, hy, hz = {G.mjGEOM_BOX: (sz[0], sz[1], sz[2]), G.mjGEOM_SPHERE: (sz[0],) * 3,
                              G.mjGEOM_CAPSULE: (sz[0], sz[0], sz[1] + sz[0]),
                              G.mjGEOM_CYLINDER: (sz[0], sz[0], sz[1]),
                              G.mjGEOM_ELLIPSOID: (sz[0], sz[1], sz[2])}.get(t, (0.0, 0.0, 0.0))
                if hx + hy + hz == 0:
                    continue
                self.local[g] = np.array([(sx * hx, sy * hy, sz_ * hz) for sx in (-1, 1) for sy in (-1, 1)
                                          for sz_ in (-1, 1)])

    def joint_reading(self, data):
        """The robot's joint readings (encoders) from a running cell."""
        return {j: data.qpos[self.m.jnt_qposadr[j]] for j in self.joints}

    def mask(self, calib, q):
        from PIL import Image, ImageDraw
        m, d = self.m, self.d
        for j, v in q.items():
            d.qpos[m.jnt_qposadr[j]] = v
        self.mujoco.mj_kinematics(m, d)
        img = Image.new("1", (calib.w, calib.h), 0)
        dr = ImageDraw.Draw(img)
        for g, loc in self.local.items():
            W = loc @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
            c = (W - calib.pos) @ calib.rot
            uv = np.column_stack([calib.cx + calib.f * c[:, 0] / -c[:, 2], calib.cy - calib.f * c[:, 1] / -c[:, 2]])
            try:
                h = self.hull(uv)
                dr.polygon([tuple(p) for p in uv[h.vertices]], fill=1)
            except Exception:  # noqa: BLE001 (a degenerate outline: its points' box)
                dr.rectangle([*uv.min(axis=0), *uv.max(axis=0)], fill=1)
        mk = np.array(img, bool)
        return ndimage.binary_dilation(mk, iterations=ROBOT_MASK_GROW_PX)


def corners_hidden(mask, calib, rt, r):
    """Whether the robot covers any of a rack's four corners (where the mark or the bare grid must be seen)."""
    w, d = rt.size_xy
    c, s_ = math.cos(r["yaw"]), math.sin(r["yaw"])
    for sx in (-1, 1):
        for sy in (-1, 1):
            lx, ly = sx * (w / 2 - rt.pitch / 2), sy * (d / 2 - rt.pitch / 2)
            xy = (r["centre"][0] + c * lx - s_ * ly, r["centre"][1] + s_ * lx + c * ly)
            if hidden_by_mask(mask, calib, xy, rt.pitch / 2, rt.grid_z, rt.grid_z + cfg.MARK_H + 0.01):
                return True
    return False


def rack_under_arm(mask, calib, rt, r, n=6):
    """T029: whether the robot covers any part of a rack's footprint (an n x n grid of points at the grid's height)."""
    w, d = rt.size_xy
    c, s_ = math.cos(r["yaw"]), math.sin(r["yaw"])
    for lx in np.linspace(-w / 2, w / 2, n):
        for ly in np.linspace(-d / 2, d / 2, n):
            for z in (rt.grid_z, rt.grid_z + 0.12):
                u, v = calib.project([r["centre"][0] + c * lx - s_ * ly, r["centre"][1] + s_ * lx + c * ly, z])
                iu, iv = int(round(u)), int(round(v))
                if 0 <= iv < mask.shape[0] and 0 <= iu < mask.shape[1] and mask[iv, iu]:
                    return True
    return False


def hidden_by_mask(mask, calib, centre, radius, z0, z1):
    """Whether any of a column's sample points (a ring of the radius and the centre, at three heights) falls on the
    robot in the image: then what is in it is not visible this look."""
    pts = [(centre[0] + radius * math.cos(a), centre[1] + radius * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 9)[:-1]]
    pts.append(tuple(centre))
    for x, y in pts:
        for z in np.linspace(z0, z1, 3):
            u, v = calib.project([x, y, z])
            iu, iv = int(round(u)), int(round(v))
            if 0 <= iv < mask.shape[0] and 0 <= iu < mask.shape[1] and mask[iv, iu]:
                return True
    return False


class IdentificationAgent:
    """Runtime wrapper. look(rgb, depth) -> report. One instance per cell (it keeps the network and the camera)."""

    def __init__(self, calib, checkpoint=CHECKPOINT, device="cpu", net=None):
        import torch
        self.torch = torch
        self.calib = calib
        self.device = device
        if net is None:
            net = build_net()
            state = torch.load(checkpoint, map_location=device)
            net.load_state_dict(state["model"])
        self.net = net.to(device).eval()

    def classify(self, props, batch=256):
        torch = self.torch
        if not props:
            return
        X = np.stack([p["crop"] for p in props])
        F = np.stack([p["feat"] for p in props])
        with torch.no_grad():
            pc, pp = [], []
            for k in range(0, len(X), batch):
                a, b = self.net(torch.from_numpy(X[k:k + batch]).to(self.device),
                                torch.from_numpy(F[k:k + batch]).to(self.device))
                pc.append(torch.softmax(a, 1).cpu().numpy())
                pp.append(torch.softmax(b, 1).cpu().numpy())
        pc, pp = np.concatenate(pc), np.concatenate(pp)
        for p, c, q in zip(props, pc, pp):
            k = int(c.argmax())
            p.update({"class": lw.CLASSES[k], "conf": float(c[k]), "probs": c.round(4).tolist(),
                      "pose": "standing" if q[0] >= q[1] else "lying"})
            if (EMPTY_GATE and p["kind"] == "slot" and p["hole_seen"] >= EMPTY_SEEN_MIN
                    and p["hole_high"] < EMPTY_HIGH_MAX):
                # fixed rule (v2.1): a hole the camera sees and that shows only the rack's base is empty, whatever
                # the network says (it erred on empty holes half hidden by tall neighbours at the image's edge)
                p.update({"class": "none", "conf": 1.0, "gate": "empty", "net_class": lw.CLASSES[k]})
            elif PLAUSIBLE_GATE and p["class"] not in ("none", "other"):
                why = implausible(p, self._rack_types)
                if why:
                    # fixed rule (v3): the network's class must fit the slot and the measured height; if not, the
                    # object is unidentified (the operator decides), whatever the network's confidence
                    p.update({"net_conf": p["conf"], "net_class": p["class"], "conf": 0.0, "gate": "implausible: " + why})

    def look(self, rgb, depth, keep_crops=False, robot_mask=None):
        """robot_mask: where the robot is in the image (RobotMask.mask, from its joint readings), or None."""
        t0 = time.perf_counter()
        P = self.calib.points(depth).reshape(-1, 3)
        if robot_mask is not None:
            P = P.copy()
            P[robot_mask.reshape(-1)] = np.nan
        if LEVEL:
            P, plane = level(P)
        om = Ortho(P, rgb)
        t1 = time.perf_counter()
        sel = np.isfinite(P[:, 2]) & (P[:, 2] < ROBOT_ABOVE_M)
        racks = find_racks(P[sel])
        col = rgb.reshape(-1, 3)[sel]
        for r in racks:
            rt = RACK_TYPES[r["type"]]
            r["check"] = rack_check(om, rt, r["centre"], r["yaw"])
            r["checked"] = (not RACK_CHECK) or r["check"]["ratio2"] >= CHECK_MIN
            r["under_arm"] = robot_mask is not None and rack_under_arm(robot_mask, self.calib, rt, r)
            # no second search for a rack the arm covers in part: the hidden part gives no misses, so a wrong pose
            # could pass (development: a 15 mL rack under the arm, refitted 20 mm off, gave 4 false alarms)
            if RACK_CHECK and REFIT and not r["checked"] and not r["under_arm"]:
                c2, y2, ch2 = rack_refit(om, rt, r["centre"], r["yaw"])
                r["refit"] = {"from": {"centre": r["centre"], "yaw": r["yaw"], "check": r["check"]},
                              "centre": c2, "yaw": y2, "check": ch2, "accepted": ch2["ratio2"] >= CHECK_MIN}
                if ch2["ratio2"] >= CHECK_MIN:
                    r.update(centre=c2, yaw=y2, check=ch2, checked=True)
            r["mark"] =read_mark(P[sel], col, rt, r["centre"], r["yaw"])
            if robot_mask is not None and r["mark"]["status"] == "ok" and corners_hidden(robot_mask, self.calib, rt, r):
                r["mark"] = {"status": "unread", "reason": "a corner hidden by the arm"}
            r["yaw_full"] = r["mark"]["yaw"] if r["mark"]["status"] == "ok" else r["yaw"]
            r["orientation"] = "read" if r["mark"]["status"] == "ok" else "unread"
        t2 = time.perf_counter()
        props, _ = proposals(om, racks)
        t3 = time.perf_counter()
        self._rack_types = [r["type"] for r in racks]
        hidden = []
        if robot_mask is not None:
            keep = []
            for p in props:
                if p["kind"] == "slot":
                    rt = RACK_TYPES[racks[p["rack"]]["type"]]
                    rad, z0 = rt.pitch / 2, rt.base_t
                else:
                    rad, z0 = float(p["feat"][2]) * 0.2 / 2 + 0.01, 0.0
                (hidden if hidden_by_mask(robot_mask, self.calib, p["centre"], rad, z0, HIDDEN_TOP_M) else keep).append(p)
            props = keep
        self.classify(props)
        t4 = time.perf_counter()
        objects, notes = [], []
        gates = []
        for p in props:
            if "gate" in p:
                gates.append({"kind": p["kind"], "centre": p["centre"], "gate": p["gate"], "net_class": p.get("net_class", p["class"]),
                              **({"rack": p["rack"], "slot": p["slot"]} if p["kind"] == "slot" else {})})
            oop, why = judge(p, racks)
            if p["class"] == "none" and not oop:
                continue
            rec = {k: p[k] for k in ("kind", "centre", "class", "conf", "pose", "probs", "gate", "net_class", "net_conf")
                   if k in p}
            if p["kind"] == "slot":
                rec.update(rack=p["rack"], rack_type=racks[p["rack"]]["type"], slot=p["slot"])
            rec.update(out_of_place=oop, reason=why)
            if keep_crops:
                rec["crop"], rec["feat"] = p["crop"], p["feat"]
            objects.append(rec)
            if oop:
                notes.append(why)
        for p in hidden:     # under the arm in this look: no label, no judgement
            rec = {"kind": p["kind"], "centre": p["centre"], "class": "hidden", "conf": 0.0, "out_of_place": False,
                   "reason": None}
            if p["kind"] == "slot":
                rec.update(rack=p["rack"], rack_type=racks[p["rack"]]["type"], slot=p["slot"])
            objects.append(rec)
        for k, r in enumerate(racks):
            if r["orientation"] == "unread" and r["checked"]:
                notes.append(f"{r['type']} at ({r['centre'][0]:.2f}, {r['centre'][1]:.2f}) m: orientation mark not read "
                             f"({r['mark']['reason']})")
        t5 = time.perf_counter()
        unchecked = [{"type": r["type"], "centre": r["centre"], "check": r["check"]} for r in racks if not r["checked"]]
        return {"racks": racks, "objects": objects, "notifications": notes, "gates": gates, "unchecked_racks": unchecked,
                "timing_s": {"ortho": round(t1 - t0, 3), "racks_marks": round(t2 - t1, 3),
                             "proposals": round(t3 - t2, 3), "classify": round(t4 - t3, 3),
                             "total": round(t5 - t0, 3)}}


class IdentificationAgentV5:
    """v5 runtime: look(views) -> report (the keys of v4's report). views: [{"calib", "depth", "rgb", "mask" (the
    robot's outline in that view, RobotMask.mask from the robot's joint readings, or None)}], the overhead camera
    first. One instance per cell (it keeps the network). types, expects: the holder table (default: the cell's)."""

    def __init__(self, checkpoint=CHECKPOINT, device="cpu", net=None, types=None, expects=None):
        import torch
        self.torch = torch
        self.device = device
        self.types = types or RACK_TYPES
        self.expects = expects or RACK_EXPECTS
        if net is None:
            state = torch.load(checkpoint, map_location=device)
            net = build_net(state.get("arch", "idnet"))
            net.load_state_dict(state["model"])
        self.net = net.to(device).eval()

    def classify(self, props, rack_types, batch=256):
        torch = self.torch
        if not props:
            return
        X = np.stack([p["crop"] for p in props])
        F = np.stack([p["feat"] for p in props])
        with torch.no_grad():
            pc, pp = [], []
            for k in range(0, len(X), batch):
                a, b = self.net(torch.from_numpy(X[k:k + batch]).to(self.device),
                                torch.from_numpy(F[k:k + batch]).to(self.device))
                pc.append(torch.softmax(a, 1).cpu().numpy())
                pp.append(torch.softmax(b, 1).cpu().numpy())
        pc, pp = np.concatenate(pc), np.concatenate(pp)
        for p, c, q in zip(props, pc, pp):
            k = int(c.argmax())
            p.update({"class": lw.CLASSES[k], "conf": float(c[k]), "probs": c.round(4).tolist(),
                      "pose": "standing" if q[0] >= q[1] else "lying"})
            if (LYING_CLASS and p["kind"] == "free" and p["pose"] == "lying"
                    and p["class"] not in ("none", "other")):
                # step 3: a lying object's size is not read reliably from above (development: 30 of 92 lying tubes
                # got the right tube class); the shape is. Reported as "lying object", its confidence the pose's;
                # the network's class kept as net_class
                p.update({"net_class": p["class"], "net_conf": p["conf"], "class": LYING_CLASS, "conf": float(q[1])})
            if (EMPTY_GATE and p["kind"] == "slot" and p["hole_seen"] >= EMPTY_SEEN_MIN
                    and p["hole_high"] < EMPTY_HIGH_MAX):
                p.update({"class": "none", "conf": 1.0, "gate": "empty", "net_class": lw.CLASSES[k]})
            elif PLAUSIBLE_GATE and p["class"] not in ("none", "other", LYING_CLASS):
                why = implausible(p, rack_types, self.types)
                if why:
                    p.update({"net_conf": p["conf"], "net_class": p["class"], "conf": 0.0, "gate": "implausible: " + why})

    def v4_fallback(self, props, views):
        """Step 6: v4's reading for a slot whose hole v5 cannot see, on v4's own camera only. Under strong depth noise
        a cryovial deep in a 15 mL rack leaves almost no depth in its hole (hole_seen about 0.02), so v5's map has
        neither height nor colour there and reads it empty; v4 crops the camera image itself and reads it. Only for a
        view that carries "v4_calib" (v4's calibrated overhead camera, T024's rack_rgbd, where v4's published T029
        figures hold); never on the D455, where v4 is not reliable. Each slot v5 reads "none" with less than
        EMPTY_SEEN_MIN of its hole seen takes v4's reading at that slot (within 10 mm) when v4 reads an object there
        with at least CONF_MIN. Returns the number of slots changed."""
        v = next((v for v in views if v.get("v4_calib") is not None), None)
        cand = [p for p in props if p["kind"] == "slot" and p["class"] == "none" and p["hole_seen"] < EMPTY_SEEN_MIN]
        if v is None or not cand:
            return 0
        import agent_id as A4
        rep4 = A4.IdentificationAgent(v["v4_calib"], net=A4.shared_net()).look(v["rgb"], v["depth"],
                                                                               robot_mask=v.get("mask"))
        n = 0
        for p in cand:
            near = [o for o in rep4["objects"] if o["kind"] == "slot"
                    and math.hypot(o["centre"][0] - p["centre"][0], o["centre"][1] - p["centre"][1]) < V4_FALLBACK_M]
            if near and near[0]["class"] not in ("none", "hidden") and near[0]["conf"] >= CONF_MIN:
                p.update(net_class=p["class"], net_conf=p["conf"], **{"class": near[0]["class"]},
                         conf=float(near[0]["conf"]), gate="v4 reading")
                n += 1
        return n

    def look(self, views, keep_crops=False, mode="first"):
        t0 = time.perf_counter()
        with np.errstate(all="ignore"):
            om = ortho_map(views, mode)
            t1 = time.perf_counter()
            om, racks = locate(views, mode=mode, types=self.types, om=om)
            t2 = time.perf_counter()
            props, _ = proposals(om, racks, self.types)
        t3 = time.perf_counter()
        rack_types = [r["type"] for r in racks]
        hidden, keep = [], []
        for p in props:
            if p["kind"] == "slot":
                rt = self.types[racks[p["rack"]]["type"]]
                rad, z0 = rt.pitch / 2, rt.base_t
            else:
                rad, z0 = float(p["feat"][2]) * 0.2 / 2 + 0.01, 0.0
            (hidden if hidden_in_all(views, p["centre"], rad, z0, HIDDEN_TOP_M) else keep).append(p)
        props = keep
        counts = {"slot": sum(p["kind"] == "slot" for p in props), "free": sum(p["kind"] == "free" for p in props),
                  "hidden": len(hidden)}
        self.classify(props, rack_types)
        v4n = self.v4_fallback(props, views) if V4_FALLBACK else 0
        t4 = time.perf_counter()
        objects, notes, gates = [], [], []
        for p in props:
            if "gate" in p:
                gates.append({"kind": p["kind"], "centre": p["centre"], "gate": p["gate"],
                              "net_class": p.get("net_class", p["class"]),
                              **({"rack": p["rack"], "slot": p["slot"]} if p["kind"] == "slot" else {})})
            oop, why = judge(p, racks, self.expects)
            if p["class"] == "none" and not oop:
                continue
            rec = {k: p[k] for k in ("kind", "centre", "class", "conf", "pose", "probs", "gate", "net_class", "net_conf")
                   if k in p}
            if p["kind"] == "slot":
                rec.update(rack=p["rack"], rack_type=racks[p["rack"]]["type"], slot=p["slot"], used=p["used"],
                           hole_seen=round(p["hole_seen"], 3), hole_high=p["hole_high"])
            rec.update(out_of_place=oop, reason=why)
            if keep_crops:
                rec["crop"], rec["feat"] = p["crop"], p["feat"]
            objects.append(rec)
            if oop:
                notes.append(why)
        for p in hidden:     # under the arm in every camera this look: no label, no judgement
            rec = {"kind": p["kind"], "centre": p["centre"], "class": "hidden", "conf": 0.0, "out_of_place": False,
                   "reason": None}
            if p["kind"] == "slot":
                rec.update(rack=p["rack"], rack_type=racks[p["rack"]]["type"], slot=p["slot"], used=p["used"],
                           hole_seen=round(p["hole_seen"], 3), hole_high=p["hole_high"])
            objects.append(rec)
        for r in racks:
            if r["orientation"] == "unread" and r["checked"]:
                notes.append(f"{r['type']} at ({r['centre'][0]:.2f}, {r['centre'][1]:.2f}) m: orientation mark not "
                             f"read ({r['mark'].get('reason')})")
        t5 = time.perf_counter()
        unchecked = [{"type": r["type"], "centre": r["centre"], "check": r["check"]} for r in racks if not r["checked"]]
        return {"racks": racks, "objects": objects, "notifications": notes, "gates": gates, "unchecked_racks": unchecked,
                "proposal_counts": counts,
                "timing_s": {"ortho": round(t1 - t0, 3), "racks_marks": round(t2 - t1, 3),
                             "proposals": round(t3 - t2, 3), "classify": round(t4 - t3, 3),
                             "total": round(t5 - t0, 3)}}


# --- link to the cell (T024 phase 4) ---------------------------------------------------------------------------
_NET = None


def shared_net():
    """The trained network, loaded once per process."""
    global _NET
    if _NET is None:
        import torch
        torch.set_num_threads(TORCH_THREADS)
        net = build_net()
        net.load_state_dict(torch.load(CHECKPOINT, map_location="cpu")["model"])
        _NET = net.eval()
    return _NET


class CellLink:
    """The agent attached to a running cell: the overhead camera's colour image (rendered here) with the depth frame
    the supervisor's camera has just captured (vision.OverheadCamera), both of the same simulator state."""

    def __init__(self, model):
        import mujoco
        self.model = model
        name, _, _, _, (w, h) = cfg.SUPERVISOR_CAMERA
        self.cam_name = name
        self.renderer = mujoco.Renderer(model, height=h, width=w)
        self.agent = None
        self.calib = None
        self.robot = RobotMask(model) if ROBOT_MASK else None

    def _rgb(self, data):
        self.renderer.update_scene(data, camera=self.cam_name)
        return self.renderer.render().copy()

    def _calib(self, data):
        if self.calib is None:
            self.calib = CameraCalib.from_config()      # the mount, from the cell's configuration; not the simulator
        return self.calib

    def mark(self, data, depth, rt, centre, yaw):
        """Read the A1 mark of a rack the fixed finder has placed at (centre, yaw modulo a half turn)."""
        with np.errstate(all="ignore"):
            P = self._calib(data).points(depth).reshape(-1, 3)
            if LEVEL:
                P, _ = level(P)
            res = read_mark(P, self._rgb(data).reshape(-1, 3), rt, centre, yaw)
            if self.robot is not None and res["status"] == "ok":
                mk = self.robot.mask(self.calib, self.robot.joint_reading(data))
                if corners_hidden(mk, self.calib, rt, {"centre": centre, "yaw": yaw}):
                    res = {"status": "unread", "reason": "a corner hidden by the arm"}
            return res

    def look(self, data, depth):
        if self.agent is None:
            self.agent = IdentificationAgent(self._calib(data), net=shared_net())
        with np.errstate(all="ignore"):
            mk = self.robot.mask(self._calib(data), self.robot.joint_reading(data)) if self.robot is not None else None
            return self.agent.look(self._rgb(data), depth, robot_mask=mk)

    def close(self):
        self.renderer.close()
