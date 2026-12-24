"""The AI agent for object identification (T024, D57; the rack mark D61). It replaces D29's holding network.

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
CHECKPOINT = Path(__file__).resolve().parents[1] / "supervisor" / "agent_id_model.pt"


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
        cam = np.stack([self._rx * depth, self._ry * depth, -depth], axis=-1)
        return cam @ self.rot.T + self.pos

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


# --- racks -----------------------------------------------------------------------------------------------------
def on_grid_top(rt, local_xy):
    w, d = rt.size_xy
    x, y = local_xy[:, 0], local_xy[:, 1]
    inside = (np.abs(x) <= w / 2) & (np.abs(y) <= d / 2)
    bx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= rt.bar / 2
    by = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= rt.bar / 2
    return inside & (bx | by)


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
    for tname, rt in (types or lw.RACK_TYPES).items():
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


def rack_check(om, rt, centre, yaw):
    """T029: does the rack's grid lie where the finder placed it? Every ortho-map cell well inside a bar of the placed
    grid (CHECK_INSET_M from the bar's edges) is a test: the grid's top seen there (within CHECK_BAND_M of the grid's
    height) is a hit; a surface seen clearly below it (the table, a hole's floor, a lower part of an object) is a miss,
    because nothing can be seen below a bar from above; no depth, or something higher (a cap, an object leaning over
    in perspective), says nothing. Returns {"hits", "misses", "ratio"} (ratio: hits / (hits + misses))."""
    w, d = rt.size_xy
    r = math.hypot(w, d) / 2
    a, b = om.cell(np.asarray(centre) - r), om.cell(np.asarray(centre) + r) + 1
    a, b = np.clip(a, 0, N), np.clip(b, 0, N)
    ii, jj = np.meshgrid(np.arange(a[0], b[0]), np.arange(a[1], b[1]), indexing="ij")
    wx, wy = ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2
    c, s = math.cos(yaw), math.sin(yaw)
    x = (wx - centre[0]) * c + (wy - centre[1]) * s
    y = -(wx - centre[0]) * s + (wy - centre[1]) * c
    inside = (np.abs(x) <= w / 2 - CHECK_INSET_M) & (np.abs(y) <= d / 2 - CHECK_INSET_M)
    half = rt.bar / 2 - CHECK_INSET_M
    bx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= half
    by = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= half
    z = om.Z[ii, jj]
    test = inside & (bx | by) & np.isfinite(z)
    hits = int((test & (np.abs(z - rt.grid_z) <= CHECK_BAND_M)).sum())
    misses = int((test & (z < rt.grid_z - CHECK_BAND_M)).sum())
    # the grid's top seen well inside a hole of the placed grid: a bar where the placed grid has none
    hx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) >= rt.bar / 2 + CHECK_INSET_M
    hy = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) >= rt.bar / 2 + CHECK_INSET_M
    stray = int((inside & hx & hy & np.isfinite(z) & (np.abs(z - rt.grid_z) <= BAND_M)).sum())
    return {"hits": hits, "misses": misses, "stray": stray, "ratio": round(hits / max(hits + misses, 1), 4),
            "ratio2": round(hits / max(hits + misses + stray, 1), 4)}


def _check_values(om, rt, centres, yaw, box):
    """rack_check's hits - 3 (misses + stray) for many centres at one yaw, computed together (T030). Each value is the
    one rack_check gives: the same cells (box holds every cell any of the centres' own boxes holds that can count:
    only cells inside the footprint count), the same arithmetic in the same order."""
    w, d = rt.size_xy
    ii, jj = box
    wx, wy = ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2
    z = om.Z[ii, jj]
    fin = np.isfinite(z)
    at_grid = fin & (np.abs(z - rt.grid_z) <= CHECK_BAND_M)
    below = fin & (z < rt.grid_z - CHECK_BAND_M)
    stray_z = fin & (np.abs(z - rt.grid_z) <= BAND_M)
    c, s = math.cos(yaw), math.sin(yaw)
    half = rt.bar / 2 - CHECK_INSET_M
    out = np.empty(len(centres), np.int64)
    for k0 in range(0, len(centres), REFIT_CHUNK):
        cc = centres[k0:k0 + REFIT_CHUNK]
        cx, cy = cc[:, 0][:, None], cc[:, 1][:, None]
        x = (wx[None] - cx) * c + (wy[None] - cy) * s
        y = -(wx[None] - cx) * s + (wy[None] - cy) * c
        inside = (np.abs(x) <= w / 2 - CHECK_INSET_M) & (np.abs(y) <= d / 2 - CHECK_INSET_M)
        mx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2)
        my = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2)
        test = inside & ((mx <= half) | (my <= half))
        hits = (test & at_grid[None]).sum(axis=1)
        misses = (test & below[None]).sum(axis=1)
        stray = (inside & (mx >= rt.bar / 2 + CHECK_INSET_M) & (my >= rt.bar / 2 + CHECK_INSET_M) & stray_z[None]).sum(axis=1)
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
    """The A1 corner of a rack found at (centre, yaw modulo a half turn). Returns {"status": "ok", "yaw": the full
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
        return (m["mark"] >= MARK_MIN_PTS and m["blue"] >= MARK_BLUE_MIN and o["mark"] <= MARK_NEG_PTS
                and o["grid"] >= GRID_SEEN_MIN)
    if others > MARK_NEG_PTS:
        return {"status": "unread", "reason": "mark-height points at a side corner", **rec}
    ra, rb = confirmed(a, b), confirmed(b, a)
    if ra == rb:
        return {"status": "unread", "reason": "mark at both corners" if ra else "mark not confirmed", **rec}
    full = yaw if ra else yaw + math.pi
    return {"status": "ok", "yaw": round((full + math.pi) % (2 * math.pi) - math.pi, 5), "flip": not ra, **rec}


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


def make_crop(om, centre, yaw, member):
    """6 x CROP x CROP: height, valid, r, g, b (inside the proposal), and the proposal's mask."""
    i, j, ok, _, _ = om.sample(centre, yaw)
    zc = om.Z[i, j]
    m = member(i, j) & ok
    valid = np.isfinite(zc) & m
    x = np.zeros((6, CROP, CROP), np.float32)
    x[0] = np.where(valid, zc / 0.2, 0.0)
    x[1] = valid
    col = om.C[i, j].astype(np.float32) / 255.0
    x[2:5] = np.where(valid[None], col.transpose(2, 0, 1), 0.0)
    x[5] = m
    return x


def proposals(om, racks):
    """Slot proposals for each rack found, then free proposals. Each: kind, where, crop, features, centre."""
    out = []
    free = np.isfinite(om.Z) & (om.Z > FREE_ABOVE_M) & (om.Z < ROBOT_ABOVE_M)
    ii, jj = np.meshgrid(np.arange(N), np.arange(N), indexing="ij")
    wx, wy = ii * RES - HALF + RES / 2, jj * RES - HALF + RES / 2
    free &= np.hypot(wx, wy) > ROBOT_BASE_R
    for ri, r in enumerate(racks):
        rt = lw.RACK_TYPES[r["type"]]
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
            x = make_crop(om, c, yaw_slots, member)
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
            out.append({"kind": "slot", "rack": ri, "slot": [si, sj], "centre": [float(c[0]), float(c[1])],
                        "crop": x, "feat": feat, "hole_seen": float(seen.sum() / max(hole.sum(), 1)),
                        "hole_high": int(high.sum()),
                        "hole_top": float(om.Z[sub][seen].max()) if seen.any() else 0.0})
    # One object can show as several groups (a lying tube's thin tip apart from its body): groups closer than
    # GROUP_M are one proposal (objects on the table are farther apart than that in every scene drawn).
    free &= np.isfinite(om.Z)
    grp, nlab = ndimage.label(ndimage.binary_dilation(free, iterations=int(GROUP_M / RES)), structure=np.ones((3, 3)))
    lab = np.where(free, grp, 0)
    if nlab:
        objs = ndimage.find_objects(lab)
        for k, sl in enumerate(objs, 1):
            msk = lab[sl] == k
            if msk.sum() < FREE_MIN_CELLS:
                continue
            zv = om.Z[sl][msk]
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
def build_net():
    import torch
    from torch import nn

    class IdNet(nn.Module):
        """A small CNN on the 6-channel crop plus the size measurements; heads: class (7) and pose (standing,
        lying)."""

        def __init__(self):
            super().__init__()

            def block(i, o):
                return nn.Sequential(nn.Conv2d(i, o, 3, padding=1), nn.BatchNorm2d(o), nn.ReLU(),
                                     nn.Conv2d(o, o, 3, padding=1), nn.BatchNorm2d(o), nn.ReLU(), nn.MaxPool2d(2))
            self.conv = nn.Sequential(block(6, 16), block(16, 32), block(32, 48), block(48, 64))   # 64 -> 4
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


# --- out of place ----------------------------------------------------------------------------------------------
def body_od(it):
    """The widest part that enters a hole (a tube's cap stays above the rack)."""
    return 2 * max(q[2] for q in it.parts if q[3] != "cap") if any(q[3] == "cap" for q in it.parts) else it.od


def expected_top(p, rt=None):
    """The height of the top of an object of the proposal's class where it is: standing in a slot (on the rack's
    base), standing on the table, or lying on the table (its widest part)."""
    it = lw.ITEMS[p["class"]]
    if p["kind"] == "slot":
        return rt.base_t + 0.0005 + it.length
    return it.length if p.get("pose") == "standing" else it.od


def implausible(p, rack_types):
    """Why the class cannot be right, from fixed geometry only (None: plausible)."""
    it = lw.ITEMS[p["class"]]
    rt = lw.RACK_TYPES[rack_types[p["rack"]]] if p["kind"] == "slot" else None
    if rt is not None and body_od(it) > rt.hole:
        return f"a {p['class']} does not fit a {rt.name} hole"
    h = expected_top(p, rt)
    # the top measured inside the hole for a slot (the slot's disc reaches the A1 mark, 15 mm above the grid: with the
    # disc, every short object in slot A1 was "unidentified" in development), the proposal's top on the table
    top = p["hole_top"] if p["kind"] == "slot" else float(p["feat"][0]) * 0.2
    if not (h - PLAUSIBLE_LO_M - PLAUSIBLE_REL * h <= top <= h + PLAUSIBLE_HI_M + PLAUSIBLE_REL * h):
        return f"top at {top * 1000:.0f} mm, a {p['class']} there would be at {h * 1000:.0f} mm"
    return None


def judge(p, racks):
    """The fixed rules on one classified proposal: (out_of_place, reason)."""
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
        return True, f"{c} {p['pose']} on the table"
    expected = lw.RACK_EXPECTS[racks[p["rack"]]["type"]]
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
            rt = lw.RACK_TYPES[r["type"]]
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
                    rt = lw.RACK_TYPES[racks[p["rack"]]["type"]]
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
