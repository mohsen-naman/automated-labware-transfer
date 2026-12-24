"""D64: the live camera stream. Frames from fixed RGB-D cameras at a fixed rate in simulated time, as a real camera
delivers them: each frame is captured at its own instant and becomes available to the software only after the
camera's latency. Consumers (supervisor/table_map.py) see only what a real camera and the robot's own joint encoders
give: the colour image, the depth image (NaN where the camera has no depth), the capture time, and the arm joint
readings at capture time. Nothing else of the simulator's state.

INTERFACE (fixed by the Main Reviewer, 10 December 2026; T032 and T033 build on it, and a change to it goes through
the Main Reviewer):
  Frame          one frame of one camera (fields below)
  CameraSpec     one camera: mount, lens, image size, rate, latency, noise model name
  CameraStream   stream(model, specs).poll(data) -> frames that became available up to data.time; call it after
                 every physics step (tools/t005_gates_check.Executor.on_step, T032)

T032 (Live Camera) adds:
  noise models   "ideal" (the exact render) and "d455": the Intel RealSense D455 of docs/T032-d455-model.md, with
                 named variants for the sensitivity checks ("d455_t0.1", "d455_s0.12", "d455_t0.5_s0.05", ...).
                 Every D455 value lives in one place, the D455 dict below, with its mark from the specification
                 (S sourced, S? sourced from memory and still to be checked, D derived, A assumed).
  specs          d455_overhead_spec() and d455_second_spec(): the two mounts of the specification (the MuJoCo
                 cameras exist only when cell_config.D455_OVERHEAD_ENABLED / D455_CORNER_ENABLED is set before the
                 cell is built); mode "1280" (1280 x 720, the chosen mode) or "848" (848 x 480, sensitivity).
  seed           CameraStream(model, specs, seed=0): the noise is reproducible from (seed, camera, seq).

What the d455 model may use (task T032 step 2, item 2): it changes the rendered images only. To know which pixel
shows clear plastic or glass it uses the simulator's segmentation, standing in for the physics of the real sensor
(see-through and scattered infrared). The frame records only the noise model's name in meta["noise"]: no
segmentation, no class mask and no truth goes into the frame.
"""
import math
import re
import zlib
from dataclasses import dataclass, field

import mujoco
import numpy as np
from scipy.ndimage import gaussian_filter

import cell_config as cfg

# --- The D455: every parameter in one place (docs/T032-d455-model.md; section and mark per value) -------------------
D455 = {
    "fovy_deg": 58.0,            # S  §1a/§4: depth V FOV 58 deg ([DS] pp. 39-40); 1280 x 720: f = 649.5 px (D)
    "fps": 30.0,                 # S  §1a: depth 1280 x 720 at 5/15/30 fps ([DS] 337029-017 Table 4-3)
    "baseline_m": 0.095,         # S  §1a: stereo baseline ([DS] 337029-017 pp. 39-40)
    "subpixel_px": 0.08,         # S? §5: disparity RMS, px ([TW]; not in [DS]); sigma_z = z^2 s / (f B)
    "temporal_share": 0.25,      # A  §5.6: share of the noise variance new each frame, the rest static; basis:
                                 #    [DS] Table 4-15 limits, temporal 1 % / spatial 2 % -> (1/2)^2 = 25 %
    "noise_corr_px": 1.5,        # A  §5.5: Gaussian smoothing of the disparity noise (stereo matching window)
    "disparity_step_px": 1 / 32,  # S?/A §5.2: disparity quantisation
    "depth_unit_m": 0.001,       # S  §2: Z16 unit
    "depth_scale_sd": 0.003,     # A  §5.4: one depth scale factor per camera, N(1, sd^2), fixed by the seed
    "min_z_m_by_size": {(1280, 720): 0.52, (848, 480): 0.35},   # S [DS] 337029-017 Table 4-12: min-Z per mode
    "max_z_m": 6.0,              # S  §2: end of the ideal range; farther: treated as no depth (A)
    "edge_step_m": 0.010,        # A  §6: a depth step larger than this between neighbouring pixels is an edge
    "edge_nan_p": 0.5,           # A  §6: an edge pixel has no depth with this probability, else a mixed value
    "clear_p": (0.60, 0.25, 0.15),  # A §6: clear plastic: (no depth, see-through depth, own depth with more noise)
    "clear_own_sigma_x": 3.0,    # A  §6: noise multiple on clear plastic that reads its own depth
    "glass_nan_p": 0.70,         # A  §6: glass: no depth; the rest split as clear plastic (see-through : own)
    "glass_name": "glass",       # A  (T034): a transparent geom whose name contains this is glass
    "rgb_noise_dn": 2.0,         # A  §8: colour noise, Gaussian, DN per channel on 0-255
    "latency_s": 0.060,          # A  §7: capture (mid-exposure) to available on the host, at 30 fps; not in [DS]
}
D455_MODES = {"1280": (1280, 720), "848": (848, 480)}   # S §1a ([DS] Table 4-3): the chosen and the sensitivity mode
# Sensitivity values (Main Reviewer, step 1 review): T033 tests its map over these.
D455_SENSITIVITY = {"temporal_share": (0.1, 0.25, 0.5, 1.0), "subpixel_px": (0.05, 0.08, 0.12),
                    "latency_s": (0.035, 0.060, 0.100), "mode": ("1280", "848")}
_VARIANT_KEYS = {"t": "temporal_share", "s": "subpixel_px"}


def noise_params(name):
    """The parameters of a noise model name: "ideal" -> None; "d455" -> D455; "d455_t<share>_s<subpixel>" (either
    suffix optional, in any order) -> D455 with those values changed, e.g. "d455_t0.5", "d455_s0.12"."""
    if name == "ideal":
        return None
    parts = name.split("_")
    if parts[0] != "d455":
        raise ValueError(f"unknown noise model {name!r}")
    p = dict(D455)
    for part in parts[1:]:
        m = re.fullmatch(r"([ts])(\d+(?:\.\d+)?)", part)
        if not m:
            raise ValueError(f"unknown noise model variant {part!r} in {name!r}")
        p[_VARIANT_KEYS[m.group(1)]] = float(m.group(2))
    if not 0.0 <= p["temporal_share"] <= 1.0 or p["subpixel_px"] < 0:
        raise ValueError(f"noise model {name!r} out of range")
    return p


def d455_variants():
    """The noise model names of the sensitivity checks (one value changed at a time; latency and mode are spec
    arguments)."""
    out = ["d455"]
    out += [f"d455_t{v:g}" for v in D455_SENSITIVITY["temporal_share"] if v != D455["temporal_share"]]
    out += [f"d455_s{v:g}" for v in D455_SENSITIVITY["subpixel_px"] if v != D455["subpixel_px"]]
    return out


@dataclass(frozen=True)
class CameraSpec:
    name: str                   # the MuJoCo camera's name (it must exist in the model)
    pos: tuple                  # mount position, m (world frame)
    target: tuple               # look-at point, m
    fovy_deg: float             # vertical field of view
    size: tuple                 # (width, height) pixels
    roll_deg: float = 0.0       # roll about the camera's own axis
    fps: float = 30.0           # frames per second (simulated time)
    latency_s: float = 0.0      # capture to available
    noise: str = "ideal"        # noise and dropout model: "ideal" (exact render), "d455" or a d455 variant


def overhead_spec(fps=30.0, latency_s=0.0, noise="ideal"):
    """The cell's existing overhead camera (cell_config.SUPERVISOR_CAMERA) as a live camera."""
    name, pos, target, fovy, size = cfg.SUPERVISOR_CAMERA
    return CameraSpec(name, tuple(pos), tuple(target), float(fovy), tuple(size), cfg.SUPERVISOR_CAMERA_ROLL_DEG,
                      fps, latency_s, noise)


def _d455_spec(mount, roll_deg, mode, latency_s, noise, fps):
    name, pos, target, fovy, _ = mount
    noise_params(noise)                                  # reject an unknown name now, not at the first frame
    return CameraSpec(name, tuple(pos), tuple(target), float(fovy), D455_MODES[mode], float(roll_deg),
                      D455["fps"] if fps is None else float(fps),
                      D455["latency_s"] if latency_s is None else float(latency_s), noise)


def d455_overhead_spec(mode="1280", latency_s=None, noise="d455", fps=None):
    """The overhead D455 (docs/T032-d455-model.md §9, camera A): needs cell_config.D455_OVERHEAD_ENABLED."""
    return _d455_spec(cfg.D455_OVERHEAD, cfg.D455_OVERHEAD_ROLL_DEG, mode, latency_s, noise, fps)


def d455_second_spec(mode="1280", latency_s=None, noise="d455", fps=None):
    """The second D455, above the front-right corner (§9, camera B): needs cell_config.D455_CORNER_ENABLED."""
    return _d455_spec(cfg.D455_CORNER, cfg.D455_CORNER_ROLL_DEG, mode, latency_s, noise, fps)


@dataclass
class Frame:
    camera: str                 # CameraSpec.name
    seq: int                    # 0, 1, 2, ... per camera
    t_capture: float            # simulated time of the exposure, s
    t_ready: float              # t_capture + latency: when the software may use it
    rgb: np.ndarray             # (h, w, 3) uint8
    depth: np.ndarray           # (h, w) float32 metres along the optical axis; NaN = no depth at that pixel
    joints: np.ndarray          # arm joint readings at t_capture (cell_config.ARM_JOINTS order), rad
    meta: dict = field(default_factory=dict)   # e.g. the noise model's name; never simulator truth


def _rng(seed, camera, *key):
    return np.random.default_rng([int(seed) & 0xFFFFFFFF, zlib.crc32(camera.encode()), *key])


_STATIC, _TEMPORAL = 1, 2


def transparent_geoms(model, glass_name=D455["glass_name"]):
    """Geoms the D455 treats as clear (their rendered colour is transparent: alpha < 1, from the cell's materials),
    and the subset that is glass (name contains glass_name). Configuration, not state: fixed per model."""
    clear, glass = [], []
    for g in range(model.ngeom):
        mat = model.geom_matid[g]
        alpha = model.mat_rgba[mat, 3] if mat >= 0 else model.geom_rgba[g, 3]
        if alpha < 1.0:
            clear.append(g)
            if glass_name and glass_name in (model.geom(g).name or ""):
                glass.append(g)
    return np.array(clear, np.int64), np.array(glass, np.int64)


class _Passes:
    """The d455 camera's renders on one GL context and one scene (T032 step 4): one scene update per frame, then
    (1) the colour image, (2) one segmentation-mode pass read for both the segmentation and the depth (the depth
    renderer of mujoco.Renderer also renders in segmentation mode, so the depth buffer is the same), (3) the depth
    behind the clear geoms, read only over the rows and columns that need it. Pixel values are those of separate
    mujoco.Renderer objects (MuJoCo 3.8.1 classic renderer: the depth conversion and the row flip below are its own)."""

    def __init__(self, model, w, h, camera):
        self.r = mujoco.Renderer(model, height=h, width=w)
        self.w, self.h = w, h
        # Warm-up (T032 step 5): the first colour render of a new renderer can differ by a pixel from later renders
        # of the same scene (seen at 848 x 480); one discarded colour render of the model's initial state, here,
        # makes frame 0 repeatable. The renderer's state is otherwise unchanged (the scene is updated every frame).
        warm = mujoco.MjData(model)
        mujoco.mj_forward(model, warm)
        self.r.update_scene(warm, camera=camera)
        self.r.render()
        ext = model.stat.extent
        zfar, znear = np.float32(model.vis.map.zfar * ext), np.float32(model.vis.map.znear * ext)
        c = -(zfar + znear) / (zfar - znear)
        dco = -(np.float32(2) * zfar * znear) / (zfar - znear)
        self.c_coef = np.float32(-0.5) * c - np.float32(0.5)
        self.d_coef = np.float32(-0.5) * dco
        self.flip = self.r._gl_context is not None
        self.rgb_buf = np.empty((h, w, 3), np.uint8)
        self.seg_buf = np.empty((h, w, 3), np.uint8)
        self.dep_buf = np.empty((h, w), np.float32)

    def _linear(self, raw):
        return (self.d_coef / (raw.astype(np.float64) + self.c_coef)).astype(np.float32)

    def render(self, data, camera, clear_ids, glass_ids, clear_set):
        """Returns rgb (h, w, 3) uint8, depth z0 (h, w) float32, the clear and glass masks, and behind(rows, cols):
        the see-through depth at those pixels (computed on the first call, from a third pass)."""
        r = self.r
        r.update_scene(data, camera=camera)
        sc, ctx, rect = r.scene, r._mjr_context, r._rect
        if r._gl_context:
            r._gl_context.make_current()
        mujoco.mjr_render(rect, sc, ctx)                                     # (1) colour
        mujoco.mjr_readPixels(self.rgb_buf, None, rect, ctx)
        rgb = np.flipud(self.rgb_buf).copy() if self.flip else self.rgb_buf.copy()
        flags = sc.flags.copy()
        sc.flags[mujoco.mjtRndFlag.mjRND_SEGMENT] = True                     # (2) segmentation and depth
        sc.flags[mujoco.mjtRndFlag.mjRND_IDCOLOR] = True
        mujoco.mjr_render(rect, sc, ctx)
        mujoco.mjr_readPixels(self.seg_buf, self.dep_buf, rect, ctx)
        z0 = self._linear(self.dep_buf)
        img = self.seg_buf
        if not img[:, :, 2].any():                 # segment ids below 65536: the key is R + 256 G (same values)
            segimage = np.ascontiguousarray(img[:, :, :2]).view("<u2")[:, :, 0]
        else:
            segimage = img[:, :, 0].astype(np.int64) + img[:, :, 1].astype(np.int64) * 256 + \
                img[:, :, 2].astype(np.int64) * 65536
        n = sc.ngeom
        gtype = int(mujoco.mjtObj.mjOBJ_GEOM)
        clear_lut = np.zeros(n + 1, bool)
        glass_lut = np.zeros(n + 1, bool)
        for g in sc.geoms[:n]:
            if g.segid != -1 and g.objtype == gtype:
                if g.objid in clear_set:
                    clear_lut[g.segid + 1] = True
                    if g.objid in glass_ids:
                        glass_lut[g.segid + 1] = True
        clear = clear_lut[segimage]
        glass = glass_lut[segimage]
        if self.flip:
            z0, clear, glass = np.flipud(z0), np.flipud(clear), np.flipud(glass)
        state = {"done": False}

        def behind(rows, cols):
            """(3) the depth with the clear geoms moved out of view, at (rows, cols) of the flipped image."""
            if not state["done"]:
                for i in range(sc.ngeom):
                    g = sc.geoms[i]
                    if g.objtype == gtype and g.objid in clear_set:
                        g.pos[:] = (0.0, 0.0, -1e4)
                mujoco.mjr_render(rect, sc, ctx)
                state["done"] = True
            if len(rows) == 0:
                return np.empty(0, np.float32)
            r0, r1, c0, c1 = int(rows.min()), int(rows.max()), int(cols.min()), int(cols.max())
            gl_r0 = (self.h - 1 - r1) if self.flip else r0               # the framebuffer's rows run bottom-up
            sub = mujoco.MjrRect(c0, gl_r0, c1 - c0 + 1, r1 - r0 + 1)
            buf = np.empty((r1 - r0 + 1, c1 - c0 + 1), np.float32)
            mujoco.mjr_readPixels(None, buf, sub, ctx)
            lin = self._linear(buf)
            if self.flip:
                lin = np.flipud(lin)
            return lin[rows - r0, cols - c0]

        def restore():
            np.copyto(sc.flags, flags)
        return rgb, z0, clear, glass, behind, restore

    def close(self):
        self.r.close()


FRAME_WORKERS = 2         # worker threads shared by all d455 cameras for the image terms of a frame (step 4)
_FRAME_POOL = []


def _frame_pool():
    if not _FRAME_POOL:
        from concurrent.futures import ThreadPoolExecutor
        _FRAME_POOL.append(ThreadPoolExecutor(max_workers=FRAME_WORKERS, thread_name_prefix="d455-frame"))
    return _FRAME_POOL[0]


DRAW_WORKERS = 2          # worker threads per d455 camera that prepare the coming frames' random draws (step 4)
DRAW_AHEAD = 2            # frames prepared ahead (each frame's draws come from its own generator, so they are
                          # independent and can be made in parallel)


class _Draws:
    """The random draws of one frame, in the step 2 order (u, temporal noise, edge draws, colour noise), from the
    generator of (seed, camera, seq). They do not depend on the image, so the coming frames' draws are prepared in
    worker threads while the simulation runs (numpy's generator and scipy's filter release the GIL). Each frame's
    values and their order are exactly those of the step 2 code."""

    def __init__(self, model_noise):
        self.m = model_noise
        self._pool = None
        self._ahead = {}

    def compute(self, seq):
        m, p = self.m, self.m.p
        h, w = m.spec.size[1], m.spec.size[0]
        rt = _rng(m.seed, m.spec.name, _TEMPORAL, seq)
        out = {"u": rt.random((h, w), dtype=np.float32)}
        ts, corr = p["temporal_share"], p["noise_corr_px"]
        if ts > 0:
            tw = rt.standard_normal((h, w), dtype=np.float32)
            tf = (gaussian_filter(tw, corr) if corr > 0 else tw) * m.norm
            out["n"] = m.static_scaled + math.sqrt(ts) * tf
        else:
            out["n"] = m.static_field
        out["sn"] = np.float32(p["subpixel_px"]) * out["n"]               # sig * n where sig is the plain subpixel
        out["e_u"] = rt.random((h, w), dtype=np.float32)
        out["e_w"] = rt.random((h, w), dtype=np.float32)
        sd = p["rgb_noise_dn"]
        if sd > 0:
            out["rgb_n"] = sd * rt.standard_normal((h, w, 3), dtype=np.float32)
        return out

    def get(self, seq):
        fut = self._ahead.pop(seq, None)
        out = fut.result() if fut is not None else self.compute(seq)
        for k in [k for k in self._ahead if k < seq or k > seq + DRAW_AHEAD]:
            self._ahead.pop(k).cancel()
        if DRAW_WORKERS > 0:
            if self._pool is None:
                from concurrent.futures import ThreadPoolExecutor
                self._pool = ThreadPoolExecutor(max_workers=DRAW_WORKERS, thread_name_prefix="d455-draws")
            for k in range(seq + 1, seq + 1 + DRAW_AHEAD):
                if k not in self._ahead:
                    self._ahead[k] = self._pool.submit(self.compute, k)
        return out

    def close(self):
        for f in self._ahead.values():
            f.cancel()
        self._ahead.clear()
        if self._pool is not None:
            self._pool.shutdown(wait=True, cancel_futures=True)
            self._pool = None


class _D455:
    """The d455 noise model of one camera (docs/T032-d455-model.md §5-§8). Applied to the rendered images only.
    T032 step 4: the same output, bit for bit, as the step 2 code (commit 96e1a6d), computed faster: shared renders
    (_Passes), the random draws prepared ahead (_Draws), and the sparse terms (clear plastic, edges) computed only at
    the pixels they change."""

    def __init__(self, model, spec, params, seed):
        self.p, self.spec, self.seed = params, spec, seed
        w, h = spec.size
        self.f = (h / 2) / math.tan(math.radians(spec.fovy_deg) / 2)
        self.fb = self.f * params["baseline_m"]
        mz = params["min_z_m_by_size"]
        self.min_z = mz.get(tuple(spec.size), max(mz.values()))   # another size: the largest min-Z (A)
        self.clear, self.glass = transparent_geoms(model, params["glass_name"])
        self._clear_set = set(self.clear.tolist())
        self._glass_set = set(self.glass.tolist())
        r = _rng(seed, spec.name, _STATIC)
        corr = params["noise_corr_px"]
        white = r.standard_normal((h, w))
        sm = gaussian_filter(white, corr) if corr > 0 else white
        self.norm = 1.0 / float(np.std(sm))              # unit standard deviation after smoothing
        self.static_field = (sm * self.norm).astype(np.float32)
        self.scale = float(1.0 + params["depth_scale_sd"] * r.standard_normal())
        self.static_u = r.random((h, w)).astype(np.float32)          # clear plastic outcome, static part
        self.redraw = r.random((h, w)) < params["temporal_share"]     # clear pixels whose outcome changes per frame
        self.static_scaled = math.sqrt(1.0 - params["temporal_share"]) * self.static_field
        self.cols = np.arange(w, dtype=np.float32)[None, :]
        self.passes = None
        self.draws = _Draws(self)

    def open(self, model):
        w, h = self.spec.size
        self.passes = _Passes(model, w, h, self.spec.name)

    def close(self):
        if self.passes is not None:
            self.passes.close()
        self.draws.close()

    def _geometry(self, z0):
        """The terms that depend only on the rendered depth (run in a worker thread while the main thread renders the
        see-through pass): f B / z0, the edge pixels (a step larger than edge_step_m to any 4-neighbour), and the
        occlusion shadow and left invalid band of the right imager."""
        fb, es = self.fb, self.p["edge_step_m"]
        h, w = z0.shape
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = fb / z0
        mh = np.abs(z0[:, 1:] - z0[:, :-1]) > es
        mv = np.abs(z0[1:, :] - z0[:-1, :]) > es
        edge = np.zeros((h, w), bool)
        edge[:, :-1] |= mh
        edge[:, 1:] |= mh
        edge[:-1, :] |= mv
        edge[1:, :] |= mv
        ei = np.flatnonzero(edge)
        xr = self.cols - inv
        xr[~np.isfinite(xr)] = np.inf
        right_min = np.empty_like(xr)
        right_min[:, :-1] = np.minimum.accumulate(xr[:, :0:-1], axis=1)[:, ::-1]
        right_min[:, -1] = np.inf
        occ = right_min < xr - 1e-3
        occ |= xr < 0
        return inv, ei, occ

    @staticmethod
    def _colour(rgb, rgb_n):
        f = rgb.astype(np.float32)
        f += rgb_n
        f += 0.5
        np.clip(f, 0, 255, out=f)
        return f.astype(np.uint8)

    def frame(self, data, seq):
        p, fb = self.p, self.fb
        dr = self.draws.get(seq)
        rgb, z0, clear, glass, behind, restore = self.passes.render(data, self.spec.name, self.clear,
                                                                    self._glass_set, self._clear_set)
        pool = _frame_pool()
        f_geo = pool.submit(self._geometry, z0)
        f_rgb = pool.submit(self._colour, rgb, dr["rgb_n"]) if "rgb_n" in dr else None
        h, w = z0.shape
        try:
            # 1. Clear plastic and glass, at the clear pixels only (§6).
            ci = np.flatnonzero(clear)
            pn, pt, _ = p["clear_p"]
            gn = p["glass_nan_p"]
            g_rest = (1.0 - gn) / max(1e-9, (1.0 - pn))
            c_nan_i = c_thr_i = c_own_i = np.empty(0, np.int64)
            thr_z = np.empty(0, np.float32)
            if len(ci):
                u = np.where(self.redraw.ravel()[ci], dr["u"].ravel()[ci], self.static_u.ravel()[ci])
                gl = glass.ravel()[ci]
                nan_cut = np.where(gl, gn, pn)
                thr_cut = np.where(gl, gn + pt * g_rest, pn + pt)
                c_nan_i = ci[u < nan_cut]
                c_thr_i = ci[(u >= nan_cut) & (u < thr_cut)]
                c_own_i = ci[u >= thr_cut]
                if len(c_thr_i):
                    thr_z = behind(c_thr_i // w, c_thr_i % w)      # the see-through depth (third pass)
        finally:
            restore()
        inv, ei, occ = f_geo.result()
        zs = z0
        if len(c_thr_i):
            zs = z0.copy()
            zs.ravel()[c_thr_i] = thr_z

        # 2. Disparity noise, quantisation, scale (§5).
        sig_n = dr["sn"]
        if len(c_own_i):
            sig_n = sig_n.copy()
            own_sig = np.float32(p["subpixel_px"] * p["clear_own_sigma_x"])
            sig_n.ravel()[c_own_i] = own_sig * dr["n"].ravel()[c_own_i]
        with np.errstate(divide="ignore", invalid="ignore"):
            d = inv.copy()
            if len(c_thr_i):
                d.ravel()[c_thr_i] = fb / thr_z
            d += sig_n
            step = p["disparity_step_px"]
            if step > 0:
                d /= step
                np.round(d, out=d)
                d *= step
            z = np.where(d > 0, fb / d, np.nan)
            z *= self.scale
        out_of_range = (zs < self.min_z) | (zs > p["max_z_m"])
        z[out_of_range] = np.nan

        # 3. Edges and flying pixels: NaN, or a mix of the two sides (§6).
        e_u = dr["e_u"].ravel()[ei]
        nan_edge = ei[e_u < p["edge_nan_p"]]
        mix = ei[e_u >= p["edge_nan_p"]]
        if len(mix):
            r_, c_ = mix // w, mix % w
            cand = np.full((4, len(mix)), -1.0, np.float32)               # right, left, below, above (step 2 order)
            nb = np.zeros((4, len(mix)), np.int64)
            z0f = z0.ravel()
            for k, (dvv, duu) in enumerate(((0, 1), (0, -1), (1, 0), (-1, 0))):
                rr, cc = r_ + dvv, c_ + duu
                ok = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
                idx = np.where(ok, rr * w + cc, 0)
                s = np.abs(z0f[idx] - z0f[mix])
                cand[k] = np.where(ok & np.isfinite(s), s, -1.0)
                nb[k] = idx
            k_best = np.argmax(cand, axis=0)
            zf = z.ravel()
            other = zf[nb[k_best, np.arange(len(mix))]]
            ew = dr["e_w"].ravel()[mix]
            zf[mix] = ew * zf[mix] + (1.0 - ew) * other

        # 4.-5. Occlusion (from the worker), range of the final value, then the Z16 unit.
        nan = occ
        nan |= out_of_range
        nan |= ~np.isfinite(z)
        nan |= z < self.min_z
        nan |= z > p["max_z_m"]
        nan.ravel()[c_nan_i] = True
        nan.ravel()[nan_edge] = True
        unit = p["depth_unit_m"]
        if unit > 0:
            z /= unit
            np.round(z, out=z)
            z *= unit
        z[nan] = np.nan

        # 6. Colour noise (§8), from the worker.
        if f_rgb is not None:
            rgb = f_rgb.result()
        return rgb, z


class CameraStream:
    """Renders each camera at its rate in simulated time; frames are released after their latency."""

    def __init__(self, model, specs, seed=0):
        self.model = model
        self.specs = list(specs)
        self.seed = int(seed)
        self._cams = []
        for s in self.specs:
            w, h = s.size
            params = noise_params(s.noise)
            noise, rgb, dep = None, None, None
            if params is not None:                    # the d455 model renders on its own passes (step 4)
                noise = _D455(model, s, params, self.seed)
                noise.open(model)
            else:
                rgb = mujoco.Renderer(model, height=h, width=w)
                dep = mujoco.Renderer(model, height=h, width=w)
                dep.enable_depth_rendering()
            self._cams.append({"spec": s, "rgb": rgb, "depth": dep, "next": 0.0, "seq": 0, "noise": noise})
        self._jadr = [model.jnt_qposadr[model.joint(j).id] for j in cfg.ARM_JOINTS]
        self._pending = []

    def poll(self, data):
        """Capture every camera whose next exposure time has come; return the frames whose t_ready <= data.time,
        oldest first."""
        for c in self._cams:
            s = c["spec"]
            if data.time + 1e-9 >= c["next"]:
                if c["noise"] is not None:
                    rgb, depth = c["noise"].frame(data, c["seq"])
                else:
                    c["rgb"].update_scene(data, camera=s.name)
                    c["depth"].update_scene(data, camera=s.name)
                    rgb = c["rgb"].render().copy()
                    depth = c["depth"].render().astype(np.float32)
                self._pending.append(Frame(s.name, c["seq"], float(data.time), float(data.time) + s.latency_s, rgb,
                                           depth, data.qpos[self._jadr].copy(), {"noise": s.noise}))
                c["seq"] += 1
                c["next"] = c["next"] + 1.0 / s.fps if c["next"] > 0 else float(data.time) + 1.0 / s.fps
        ready = [f for f in self._pending if f.t_ready <= data.time + 1e-9]
        self._pending = [f for f in self._pending if f.t_ready > data.time + 1e-9]
        return sorted(ready, key=lambda f: (f.t_ready, f.camera))

    def close(self):
        for c in self._cams:
            for k in ("rgb", "depth", "noise"):
                if c[k] is not None:
                    c[k].close()
