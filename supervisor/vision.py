"""CPU image measurements from the fixed overhead RGB-D camera (T006).

The MuJoCo port of the earlier supervisor's V0.1 "CPU image measurements" component. It uses only the depth
image of a fixed camera whose pose and intrinsics are known (as for a calibrated lab camera)
and the nominal rack map. It never reads simulator body poses or contacts.

For one rack slot it reports:
  status      occupied | empty | unknown (the arm or another tall object hides the slot)
  cap_top_z   highest surface in the slot, metres (when occupied)
  cap_diam_mm diameter of the surface within CAP_BAND of that top (a cap seen from above)
  offset_mm   centroid of that surface relative to the nominal slot centre, x and y
"""
import math

import mujoco
import numpy as np

OCCUPIED_ABOVE_M = 0.020   # a surface this far above the rack's grid top means something is in the slot
OCCLUDED_ABOVE_CAP_M = 0.03  # a surface this far above the tallest expected cap top is the robot, not a tube
CAP_BAND_M = 0.0015        # cap-top pixels: within this of the highest surface (the flat top only; T008b:
                           # a 6 mm band took in the cap's side wall facing the camera, biasing centres up to 0.9 mm)
MIN_PIXELS = 12            # fewer occupied pixels than this counts as empty (noise floor)


def _matmul(a, b):
    """a @ b for point sets (T034 step 12, the T039e log's RuntimeWarnings at points() and find_rack()).
    numpy 2.2 on Apple's Accelerate BLAS raises divide-by-zero, overflow and invalid flags in matmul on finite inputs
    of 1000 rows or more (development check: random finite data warns, einsum on the same data does not; the depth
    frames involved were finite, 0.84 to 2.35 m). The product itself is unaffected, so the flags are silenced here and
    the result is the same, bit for bit. Rows that are not finite (a degenerate depth pixel) are not computed on: they
    come back as NaN, which every comparison downstream excludes."""
    a = np.asarray(a, float)
    ok = np.isfinite(a).all(axis=-1)
    if not ok.all():
        a = np.where(ok[..., None], a, 0.0)
    with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
        out = a @ b
    if not ok.all():
        out[~ok] = np.nan
    return out


class OverheadCamera:
    def __init__(self, model, name, size):
        self.m = model
        self.cam = model.camera(name).id
        self.w, self.h = size
        self.renderer = mujoco.Renderer(model, height=self.h, width=self.w)
        self.renderer.enable_depth_rendering()
        self.f = (self.h / 2) / math.tan(math.radians(model.cam_fovy[self.cam]) / 2)
        self.cx, self.cy = (self.w - 1) / 2, (self.h - 1) / 2
        self.depth = None
        uu, vv = np.meshgrid(np.arange(self.w), np.arange(self.h))
        self._rx = (uu - self.cx) / self.f      # ray direction in the camera frame, per unit depth
        self._ry = -(vv - self.cy) / self.f

    def capture(self, data):
        """Render one depth frame. The camera pose comes from the calibrated mount (fixed)."""
        self.renderer.update_scene(data, camera=self.cam)
        self.depth = self.renderer.render().copy()
        self.pos = data.cam_xpos[self.cam].copy()
        self.rot = data.cam_xmat[self.cam].reshape(3, 3).copy()
        return self.depth

    def project(self, p):
        c = self.rot.T @ (np.asarray(p, float) - self.pos)
        return self.cx + self.f * c[0] / -c[2], self.cy - self.f * c[1] / -c[2]

    def points(self, v0, v1, u0, u1):
        """World points for an image window, from depth."""
        d = self.depth[v0:v1, u0:u1]
        cam = np.stack([self._rx[v0:v1, u0:u1] * d, self._ry[v0:v1, u0:u1] * d, -d], axis=-1)
        return _matmul(cam, self.rot.T) + self.pos

    def measure_slot(self, centre_xy, grid_top_z, radius_m, cap_top_guess_z):
        u, v = self.project([centre_xy[0], centre_xy[1], cap_top_guess_z])
        r_px = int(math.ceil(radius_m * self.f / (self.pos[2] - cap_top_guess_z))) + 2
        u0, u1 = max(0, int(u) - r_px), min(self.w, int(u) + r_px + 1)
        v0, v1 = max(0, int(v) - r_px), min(self.h, int(v) + r_px + 1)
        pts = self.points(v0, v1, u0, u1)
        dxy = pts[..., :2] - np.asarray(centre_xy)
        # Select the slot in the image (the projected circle at cap height), not by world position:
        # anything in front of the slot (the arm, seen in perspective) must count as occluding it.
        r_img = radius_m * self.f / (self.pos[2] - cap_top_guess_z)
        vv, uu = np.mgrid[v0:v1, u0:u1]
        inside = np.hypot(uu - u, vv - v) <= r_img
        z_img = pts[..., 2][inside]
        out = {"pixels": int(inside.sum())}
        if out["pixels"] == 0:
            return {**out, "status": "unknown", "reason": "slot outside the image"}
        # Occlusion: anything in front of the slot in the image (the arm, in perspective).
        if np.max(z_img) > cap_top_guess_z + OCCLUDED_ABOVE_CAP_M:
            return {**out, "status": "unknown", "reason": "occluded", "max_z": round(float(np.max(z_img)), 4)}
        # Occupancy: only surfaces whose world position is inside the slot. Below cap height the
        # image circle also sees past the hole's edge, onto the walls of neighbouring tubes (T006 review).
        in_slot = np.hypot(dxy[..., 0], dxy[..., 1]) <= radius_m
        high = in_slot & (pts[..., 2] > grid_top_z + OCCUPIED_ABOVE_M)
        if high.sum() < MIN_PIXELS:
            return {**out, "status": "empty", "high_pixels": int(high.sum())}
        top = float(np.max(pts[..., 2][high]))
        cap = high & (pts[..., 2] > top - CAP_BAND_M)
        cap_xy = dxy[cap]
        px_area = ((self.pos[2] - top) / self.f) ** 2          # m^2 per pixel at the cap's distance
        diam = 2 * math.sqrt(cap.sum() * px_area / math.pi)
        off = cap_xy.mean(axis=0)
        return {**out, "status": "occupied", "cap_top_z": round(top, 4), "cap_diam_mm": round(diam * 1000, 1),
                "offset_mm": [round(float(off[0]) * 1000, 2), round(float(off[1]) * 1000, 2)],
                "high_pixels": int(high.sum())}

    def measure_held_tube(self, pinch, hand_rot, radius_m, length_m, tip_h_m, start_m=0.028):
        """T022 (V2): the axis of a tube held in the fingers, seen in the "show" pose (closing axis vertical, tube
        level, pointing away from the robot, so no arm link lies between the camera and the tube).

        Inputs: the depth image and the pinch pose from the arm's own joints (forward kinematics). A cylinder of
        the known body radius is fitted to the visible upper surface of the body beyond the finger pads (from
        start_m along the axis, the conical tip excluded). Returns, in the hand frame (x across the fingers, y the
        closing axis, z the tool axis): theta_deg, the tilt about the closing axis (the tube's free rotation in a
        two-finger grasp); phi_deg, the tilt along the closing axis (out of the pads' plane); offset_mm, where
        the axis crosses the hand's z = 0 plane; base_m, the distance from the pinch to the tube's base along the
        axis; n points and the fit's rms_mm. status "ok", or "no_fit" with a reason."""
        pinch, R = np.asarray(pinch, float), np.asarray(hand_rot, float)
        u0 = R[:, 2]
        corners = [pinch + u0 * a + R[:, 0] * x + R[:, 1] * y
                   for a in (0.0, length_m + 0.02) for x in (-0.07, 0.07) for y in (-0.03, 0.03)]
        uv = np.array([self.project(c) for c in corners])
        u_lo, v_lo = np.maximum(0, np.floor(uv.min(axis=0)).astype(int))
        u_hi, v_hi = np.minimum([self.w, self.h], np.ceil(uv.max(axis=0)).astype(int) + 1)
        if u_hi <= u_lo or v_hi <= v_lo:
            return {"status": "no_fit", "reason": "tube outside the image"}
        Q = (self.points(v_lo, v_hi, u_lo, u_hi).reshape(-1, 3) - pinch) @ R      # hand frame
        a = Q[:, 2]
        lat = np.hypot(Q[:, 0], Q[:, 1])
        sel = (a > start_m) & (a < length_m + 0.02) & (lat < 0.07) & (np.abs(Q[:, 1]) < 0.03)
        p = np.zeros(4)                                    # x0, y0 at z = 0; slopes dx/dz, dy/dz

        def axis(p):
            d = np.array([p[2], p[3], 1.0])
            return np.array([p[0], p[1], 0.0]), d / np.linalg.norm(d)

        def resid(p, P):
            o, d = axis(p)
            v = P - o
            return np.linalg.norm(v - np.outer(v @ d, d), axis=1) - radius_m

        base = None
        for _ in range(3):                                 # fit, then keep only the body's surface and refit
            P = Q[sel]
            if len(P) < 30:
                return {"status": "no_fit", "reason": f"{len(P)} points"}
            for _ in range(25):
                e = resid(p, P)
                J = np.empty((len(P), 4))
                for k in range(4):
                    dp = np.zeros(4)
                    dp[k] = 1e-6
                    J[:, k] = (resid(p + dp, P) - e) / 1e-6
                step = np.linalg.lstsq(J, -e, rcond=None)[0]
                p = p + step
                if np.linalg.norm(step) < 1e-9:
                    break
            o, d = axis(p)
            v = Q - o
            s = v @ d
            r = np.linalg.norm(v - np.outer(s, d), axis=1)
            on = (r < radius_m + 0.004) & (s > start_m) & (s < length_m + 0.02)
            if on.sum() < 30:
                return {"status": "no_fit", "reason": "no surface near the fitted axis"}
            base = float(np.max(s[on]))
            sel = on & (s < base - tip_h_m - 0.002) & (r > radius_m - 0.004)
        e = resid(p, Q[sel])
        o, d = axis(p)
        return {"status": "ok", "theta_deg": round(math.degrees(math.atan2(d[0], d[2])), 2),
                "phi_deg": round(math.degrees(math.asin(d[1])), 2),
                "offset_mm": [round(float(o[0]) * 1000, 2), round(float(o[1]) * 1000, 2)],
                "base_m": round(base, 4), "n": int(sel.sum()), "rms_mm": round(float(np.sqrt(np.mean(e ** 2))) * 1000, 3)}

    def close(self):
        self.renderer.close()


MARK_CORNERS_EXCLUDED = False   # T024: set with cell_config.RACK_MARK (marked racks); off, rack_offset is unchanged
MARK_MARGIN_M = 0.012           # around the mark's outline: the grid it hides in perspective (up to 8 mm) and window edges off the bars


def rack_offset(cam, rack_type, centre_xy, slot_centres, cap_top_z):
    """Measured offset of a rack from its nominal position (T007 command correction).

    Two estimates from the depth image, both independent of simulator poses:
      caps  mean centre offset of the caps in occupied slots (each cap sits in its hole with
            up to 1.5 mm of play; the mean over many slots cancels most of it);
      grid  centroid of the grid's top surface inside the rack footprint (used when fewer
            than half the slots are occupied: tall caps hide part of the grid in perspective).
    Returns None when the rack is hidden (status unknown in any slot).
    """
    rt = rack_type
    meas = [cam.measure_slot(xy, rt.grid_z, rt.pitch / 2 - 0.001, cap_top_z) for xy in slot_centres]
    if any(m["status"] == "unknown" for m in meas):
        return {"status": "unknown"}
    occ = [m for m in meas if m["status"] == "occupied"]
    if len(occ) >= len(meas) / 2:
        off = np.mean([m["offset_mm"] for m in occ], axis=0)
        return {"status": "ok", "method": "caps", "n": len(occ),
                "offset_mm": [round(float(off[0]), 2), round(float(off[1]), 2)]}
    w, dpt = rt.size_xy
    corners = [(centre_xy[0] + sx * (w / 2 + 0.02), centre_xy[1] + sy * (dpt / 2 + 0.02), rt.grid_z)
               for sx in (-1, 1) for sy in (-1, 1)]
    uv = np.array([cam.project(c) for c in corners])
    u0, v0 = np.maximum(0, np.floor(uv.min(axis=0)).astype(int))
    u1, v1 = np.minimum([cam.w, cam.h], np.ceil(uv.max(axis=0)).astype(int) + 1)
    pts = cam.points(v0, v1, u0, u1)
    dx, dy = pts[..., 0] - centre_xy[0], pts[..., 1] - centre_xy[1]
    top = (np.abs(pts[..., 2] - rt.grid_z) < 0.002) & (np.abs(dx) < w / 2 + 0.012) & (np.abs(dy) < dpt / 2 + 0.012)
    # A tube standing in the rack hides the grid around it (seen in perspective), which biased the centroid
    # by up to 3.3 mm in T008 (blocked cases). Drop the grid within 0.75 pitch of each occupied slot, and
    # the same disc mirrored through the rack centre: the grid is symmetric under a half turn, so a
    # mirrored pair of holes leaves the centroid unbiased (T008b; 0.04 mm in development).
    for slot_c, m in zip(slot_centres, meas):
        if m["status"] != "occupied":
            continue
        rel = np.asarray(slot_c, float) - np.asarray(centre_xy, float)
        for sign in (1.0, -1.0):
            sc = np.asarray(centre_xy, float) + sign * rel
            top &= np.hypot(pts[..., 0] - sc[0], pts[..., 1] - sc[1]) > rt.pitch * 0.75
    if MARK_CORNERS_EXCLUDED and top.sum() >= 200:
        # T024 (D61): the A1 mark stands above the grid at one corner and hides the grid under and around it (2.6 to
        # 4.3 mm of centroid bias in development). Drop the mark's outline, grown by MARK_MARGIN_M, at all four
        # corners, so what is left stays symmetric. The windows move with the rack: fixed windows would hold the
        # bars' ends still and halve the measured offset (0.4 mm mean error in development), so the estimate is
        # refined three times with the windows placed at the current estimate.
        from cell import mark_boxes
        boxes = mark_boxes(rt)
        sh = np.zeros(2)
        for _ in range(3):
            lx, ly = dx - sh[0], dy - sh[1]
            win = np.zeros(dx.shape, bool)
            for (hx, hy, _), (px, py, _) in boxes:
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        win |= ((np.abs(lx - sx * abs(px)) <= hx + MARK_MARGIN_M)
                                & (np.abs(ly - sy * abs(py)) <= hy + MARK_MARGIN_M))
            keep = top & ~win
            if keep.sum() < 200:
                break
            sh = np.array([dx[keep].mean(), dy[keep].mean()])
        top = keep
    if top.sum() < 200:
        return {"status": "unknown", "reason": "grid not found"}
    return {"status": "ok", "method": "grid", "n": int(top.sum()),
            "offset_mm": [round(float(dx[top].mean()) * 1000, 2), round(float(dy[top].mean()) * 1000, 2)]}


# --- T022 (V2, D53): a rack moved during a job. Used only when a V2 study switches the rack check on.
RACK_Z_BAND_M = 0.003       # grid-top points: within this of the rack type's grid height
RACK_SAMPLE_M = 0.004       # spacing of the grid-top sample points of the presence check
RACK_MOVED_BELOW = 0.5      # fewer than this share of the visible grid-top samples found: the rack is not there
RACK_MIN_VISIBLE = 40       # fewer visible samples than this: no verdict (hidden)


def _rot2(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def grid_top_samples(rt):
    """Points on the top of a rack's grid (the bars' centre lines), in the rack frame, metres."""
    w, d = rt.size_xy
    pts = []
    for k in range(rt.nx + 1):
        x = (k - rt.nx / 2) * rt.pitch
        pts += [(x, y) for y in np.arange(-d / 2 + RACK_SAMPLE_M, d / 2, RACK_SAMPLE_M)]
    for k in range(rt.ny + 1):
        y = (k - rt.ny / 2) * rt.pitch
        pts += [(x, y) for x in np.arange(-w / 2 + RACK_SAMPLE_M, w / 2, RACK_SAMPLE_M)]
    return np.array(pts)


def on_grid_top(rt, local_xy):
    """Whether rack-frame points lie on the grid's top surface (a bar or a corner post)."""
    w, d = rt.size_xy
    x, y = local_xy[:, 0], local_xy[:, 1]
    inside = (np.abs(x) <= w / 2) & (np.abs(y) <= d / 2)
    bx = np.abs(((x + rt.nx / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= rt.bar / 2
    by = np.abs(((y + rt.ny / 2 * rt.pitch) + rt.pitch / 2) % rt.pitch - rt.pitch / 2) <= rt.bar / 2
    return inside & (bx | by)


def rack_presence(cam, rt, centre_xy, yaw):
    """Is the rack's grid where the controller believes it is? Samples on the grid's top are looked up in the last
    depth frame: found (a surface at grid height within 4 mm), hidden (something higher in front: the arm, a cap in
    perspective) or missing (lower: bare table). Returns the counts and the share found among the visible ones."""
    loc = grid_top_samples(rt)
    xy = loc @ _rot2(yaw).T + np.asarray(centre_xy, float)
    found = hidden = missing = 0
    for (x, y) in xy:
        u, v = cam.project([x, y, rt.grid_z])
        ui, vi = int(round(u)), int(round(v))
        if not (0 <= ui < cam.w and 0 <= vi < cam.h):
            continue
        p = cam.points(vi, vi + 1, ui, ui + 1)[0, 0]
        if abs(p[2] - rt.grid_z) <= RACK_Z_BAND_M and math.hypot(p[0] - x, p[1] - y) <= 0.004:
            found += 1
        elif p[2] > rt.grid_z + RACK_Z_BAND_M:
            hidden += 1
        else:
            missing += 1
    vis = found + missing
    share = found / vis if vis else None
    verdict = "hidden" if vis < RACK_MIN_VISIBLE else ("moved" if share < RACK_MOVED_BELOW else "present")
    return {"verdict": verdict, "found": found, "missing": missing, "hidden": hidden,
            "share": round(share, 3) if share is not None else None}


def find_rack(cam, rt, exclude, table_half=0.8):
    """Search the whole table in the last depth frame for a rack of this type: its grid's top at the type's grid
    height, outside the footprints `exclude` [(centre xy, yaw, (w, d)), ...] (the other racks where the controller
    believes they are). Coarse: the region of grid-height points of about the rack's size, the axes of its smallest
    bounding rectangle giving the yaw modulo a half turn (the racks are not square). Fine: the pose that puts the most grid-height
    points on the grid's top surface (bars and posts), searched over x, y and yaw. The grid looks the same after a
    half turn: the caller decides between yaw and yaw + pi from what it knows is in the rack.
    Returns {"status": "ok", "centre": [x, y], "yaw": rad (in [-pi/2, pi/2)), "score": inlier count, ...} or
    {"status": "not_found", "reason": ...}."""
    from scipy import ndimage
    P = cam.points(0, cam.h, 0, cam.w).reshape(-1, 3)
    sel = (np.abs(P[:, 2] - rt.grid_z) <= RACK_Z_BAND_M) & (np.abs(P[:, 0]) < table_half) & (np.abs(P[:, 1]) < table_half)
    for c, yaw, (w, d) in exclude:
        loc = _matmul(P[:, :2] - np.asarray(c, float), _rot2(yaw))
        sel &= ~((np.abs(loc[:, 0]) < w / 2 + 0.03) & (np.abs(loc[:, 1]) < d / 2 + 0.03))
    Q = P[sel, :2]
    if len(Q) < 200:
        return {"status": "not_found", "reason": f"{len(Q)} grid-height points"}
    cell = 0.004
    ij = np.floor((Q + table_half) / cell).astype(int)
    n = int(2 * table_half / cell) + 1
    img = np.zeros((n, n), bool)
    img[ij[:, 0], ij[:, 1]] = True
    img = ndimage.binary_closing(img, iterations=3)
    lab, nlab = ndimage.label(img)
    w, d = rt.size_xy
    best = None
    for k in range(1, nlab + 1):
        cells = np.argwhere(lab == k)
        if len(cells) < 0.25 * w * d / cell ** 2:
            continue
        pts = cells * cell - table_half + cell / 2
        mean = pts.mean(axis=0)
        # The region's smallest bounding rectangle gives its axes. (Principal axes failed for the near-square 50 mL
        # rack when tall tubes hid the grid unevenly: 30 degrees off in development, so no region matched in size.)
        best_area, a = None, None
        for th in np.radians(np.arange(0.0, 90.0, 0.5)):
            u = np.array([math.cos(th), math.sin(th)])
            l2 = (pts - mean) @ np.column_stack([u, [-u[1], u[0]]])
            e = l2.max(axis=0) - l2.min(axis=0)
            if best_area is None or e[0] * e[1] < best_area:
                best_area, a = e[0] * e[1], (u if e[0] >= e[1] else np.array([-u[1], u[0]]))   # long axis
        loc = (pts - mean) @ np.column_stack([a, [-a[1], a[0]]])
        lo, hi = loc.min(axis=0), loc.max(axis=0)
        ext = hi - lo
        err = abs(ext[0] - max(w, d)) + abs(ext[1] - min(w, d))
        if err < 0.06 and (best is None or err < best[0]):
            centre = mean + np.column_stack([a, [-a[1], a[0]]]) @ ((lo + hi) / 2)
            yaw = math.atan2(a[1], a[0]) - (math.pi / 2 if d > w else 0.0)
            best = (err, centre, yaw)
    if best is None:
        return {"status": "not_found", "reason": f"no region of the rack's size among {nlab}"}
    _, centre, yaw0 = best
    near = Q[np.hypot(*(Q - centre).T) < math.hypot(w, d) / 2 + 0.03]

    def score(c, yaw):
        return int(on_grid_top(rt, (near - c) @ _rot2(yaw)).sum())

    c, yaw = np.asarray(centre, float), (yaw0 + math.pi / 2) % math.pi - math.pi / 2
    # The coarse yaw can be several degrees off (caps seen in perspective hide parts of the grid unevenly; 7 degrees
    # in development), so the first stage searches +-12 degrees and +-12 mm.
    for span, step, aspan, astep in ((0.012, 0.003, math.radians(12), math.radians(1.5)),
                                     (0.003, 0.001, math.radians(1.5), math.radians(0.5)),
                                     (0.001, 0.00025, math.radians(0.5), math.radians(0.1)),
                                     (0.0003, 0.0001, math.radians(0.1), math.radians(0.025))):
        cand = [(score(c + [dx, dy], yaw + da), dx, dy, da)
                for dx in np.arange(-span, span + 1e-9, step) for dy in np.arange(-span, span + 1e-9, step)
                for da in np.arange(-aspan, aspan + 1e-9, astep)]
        top = max(s for s, *_ in cand)
        win = np.array([(dx, dy, da) for s, dx, dy, da in cand if s == top])
        c, yaw = c + win[:, :2].mean(axis=0), yaw + float(win[:, 2].mean())
    total = len(near)
    return {"status": "ok", "centre": [round(float(c[0]), 5), round(float(c[1]), 5)],
            "yaw": round((yaw + math.pi / 2) % math.pi - math.pi / 2, 5), "score": score(c, yaw), "points": total,
            "coarse": {"centre": [round(float(x), 4) for x in centre], "yaw": round(yaw0, 4)}}


ROW_CHECK_MARGIN = 0.10     # a neighbour pose must beat the found one by this share of the found pose's grid points


def rack_row_check(cam, rt, centre_xy, yaw, max_steps=3):
    """find_rack's fine search uses only grid-height points, and the grid repeats every pitch: when a row or column
    of the rack is hidden from the camera, the pose one pitch over can score as well as the true one (T035 step 12:
    an empty cryovial rack at the rack swap, its far row unseen, found 20 mm off with 1035 against 1038 points).
    This check adds the evidence against a pose: visible points lower than the grid where the pose puts a bar (the
    table seen where the rack's edge would be). Each pose one pitch away in x and y (8 neighbours) is scored as
    grid-height points on the bars minus lower points on the bars; the found pose is kept unless a neighbour beats it
    by ROW_CHECK_MARGIN of its grid points, then repeated from the neighbour (at most max_steps moves).
    Returns {"centre": [x, y], "moved_rows": (i, j) in pitches along the rack's axes, "scores": [...]}."""
    w, d = rt.size_xy
    P = cam.points(0, cam.h, 0, cam.w).reshape(-1, 3)
    P = P[np.isfinite(P).all(axis=1)]
    c0 = np.asarray(centre_xy, float)
    P = P[np.hypot(P[:, 0] - c0[0], P[:, 1] - c0[1]) < math.hypot(w, d) / 2 + 3 * rt.pitch]
    R = _rot2(yaw)

    def net(c):
        loc = _matmul(P[:, :2] - c, R)
        on = on_grid_top(rt, loc)
        z = P[:, 2]
        hit = int((on & (np.abs(z - rt.grid_z) <= RACK_Z_BAND_M)).sum())
        low = int((on & (z < rt.grid_z - RACK_Z_BAND_M)).sum())
        return hit, low

    pos = np.zeros(2, int)
    log = []
    for _ in range(max_steps):
        cur = c0 + R @ (pos * rt.pitch)
        h0, l0 = net(cur)
        best = None
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                if i == 0 and j == 0:
                    continue
                h, l_ = net(cur + R @ (np.array([i, j]) * rt.pitch))
                if best is None or h - l_ > best[0]:
                    best = (h - l_, i, j, h, l_)
        log.append({"at": pos.tolist(), "hit": h0, "low": l0, "best_neighbour": list(best[1:])})
        if best[0] - (h0 - l0) < ROW_CHECK_MARGIN * max(h0, 1):
            break
        pos += np.array(best[1:3])
    c = c0 + R @ (pos * rt.pitch)
    return {"centre": [round(float(c[0]), 5), round(float(c[1]), 5)], "moved_rows": pos.tolist(), "scores": log}
