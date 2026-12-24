"""T032 development check: the simulated Intel RealSense D455 (sim/camera_stream.py, noise model "d455").

Usage: .venv/bin/python tools/t032_camera_check.py <output directory> [--frames N] [--quick] [--seed S]
                                                       [--other-seed S2] [--only part,part] [--noise-seeds K]
       (--seed: the seed of every noisy stream; --other-seed: the second seed of the reproducible part, default S+1;
        --noise-seeds K: the 1280 x 720 noise entries of both cameras pool seeds S..S+K-1, default 1.
        The official check (T032 step 5) is a full run, read by tools/t032_criteria.py.)
       .venv/bin/python tools/t032_camera_check.py <output directory> --step4 [--eq-frames N] [--speed-s S]
         (step 4 only: the equality test against the step 2 code and the before/after cost)

Evidence type: development check (not evidence; D36). Simulator truth (the exact render, the segmentation, the noise
model's own scale factor) is used here only to score the model against docs/T032-d455-model.md.

Parts (results in <output directory>/camera_check.json, sample images as PNG):
  calibration   CameraCalib.from_mount of each D455 spec equals the simulator's camera pose and lens
  noise         measured depth error against the model's formula sigma_z = z^2 s / (f B), at three heights (table,
                rack grid tops, cap tops), on a static scene: bias, RMS about the bias, per-pixel temporal SD and the
                static share; for both cameras at 1280 x 720 (d455), and the overhead camera's variants
  missing       share of pixels with no depth, per surface class (clear tube shell and liquid, caps, racks, table,
                robot), for both cameras; with the share expected from the model's rules and parameters on the exact
                render (step 5)
  timing        frame times against fps and latency, with physics running (1 ms steps), both D455 cameras (d455)
  reproducible  the same (seed, camera, seq) gives the same frame; another seed does not; a SHA-256 per frame, so
                that two runs can be compared (step 5)
  cost          render and noise cost per frame on this machine (wall time; the machine's load is recorded)
  equality      (step 4, amended in step 5) the faster d455 model against the step 2 code (commit STEP2_COMMIT, read
                with git show): 60 frames per camera (overhead, corner) and mode (1280, 848) of a moving scene (the
                arm sweeping over the racks, a tube lifted for a third of the frames), a SHA-256 per frame over rgb,
                depth and the NaN pattern. Frames 1-59 must equal both step 2 streams' frames. Frame 0: MuJoCo's
                first colour render of a new renderer can differ by a pixel from later ones (step 4 finding), so
                the step 5 code makes one warm-up render when a camera opens, and frame 0 must be the same in 5
                fresh streams (its match with step 2 is only reported).
  speed         (step 4) before and after, back to back: both D455 cameras, physics running, wall time in poll per
                frame and process CPU time per frame; indicative only (the machine is shared; load recorded)
"""
import json
import math
import os
import platform
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "supervisor")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402
from scipy.ndimage import maximum_filter, minimum_filter  # noqa: E402

import cell_config as cfg  # noqa: E402

cfg.D455_OVERHEAD_ENABLED = cfg.D455_CORNER_ENABLED = True   # before the cell is built (adds two cameras only)
import camera_stream as cs  # noqa: E402
import cell  # noqa: E402
from agent_id import CameraCalib  # noqa: E402

STEP2_COMMIT = "96e1a6d"  # the step 2 d455 model (reviewed and merged): the reference of the step 4 equality test
FLAT_MM = 2.0            # a pixel counts for the noise check if the exact depth varies less than this in its 5 x 5
BAND_M = 0.001           # height band around each of the three heights


def calib_check(m, d):
    out = {}
    mujoco.mj_forward(m, d)
    for mode in cs.D455_MODES:
        for spec in (cs.d455_overhead_spec(mode), cs.d455_second_spec(mode)):
            c = CameraCalib.from_mount(spec.pos, spec.target, spec.fovy_deg, spec.size, spec.roll_deg)
            cid = m.camera(spec.name).id
            out[f"{spec.name}_{mode}"] = {
                "pos_err_m": float(np.abs(c.pos - d.cam_xpos[cid]).max()),
                "rot_err": float(np.abs(c.rot - d.cam_xmat[cid].reshape(3, 3)).max()),
                "fovy_model": float(m.cam_fovy[cid]), "f_px": round(c.f, 2),
                "hfov_deg": round(2 * math.degrees(math.atan((c.w / 2) / c.f)), 2)}
    out["ok"] = all(v["pos_err_m"] < 1e-9 and v["rot_err"] < 1e-9 for v in out.values() if isinstance(v, dict))
    return out


def static_frames(m, d, spec, n, seed=0):
    """n frames of a static scene (time advanced by hand, no physics step): (exact depth, [noisy frames], stream)."""
    ideal = cs.CameraStream(m, [cs.CameraSpec(**{**spec.__dict__, "noise": "ideal", "latency_s": 0.0})])
    noisy = cs.CameraStream(m, [spec], seed=seed)
    d.time = 0.0
    mujoco.mj_forward(m, d)
    exact = ideal.poll(d)[0].depth
    frames, k = [], 0
    while len(frames) < n:                       # one capture per poll; frames arrive after the latency
        d.time = k / spec.fps + 1e-6
        frames += noisy.poll(d)
        k += 1
    ideal.close()
    return exact, frames[:n], noisy


def _edges(exact, step):
    """The model's edge rule (docs §6) on the exact depth: a step larger than `step` to any 4-neighbour."""
    with np.errstate(invalid="ignore"):
        mh = np.abs(exact[:, 1:] - exact[:, :-1]) > step
        mv = np.abs(exact[1:, :] - exact[:-1, :]) > step
    e = np.zeros(exact.shape, bool)
    e[:, :-1] |= mh
    e[:, 1:] |= mh
    e[:-1, :] |= mv
    e[1:, :] |= mv
    return e


def height_classes(spec, exact):
    """Pixels on flat surfaces at three heights. Flat (step 5): the world height varies less than FLAT_MM in the
    pixel's 5 x 5 and no edge (model rule) lies in it. Step 2 tested the depth's variation instead, which is the same
    for the overhead camera but leaves no pixels for the slanted corner view."""
    c = CameraCalib.from_mount(spec.pos, spec.target, spec.fovy_deg, spec.size, spec.roll_deg)
    finite = np.isfinite(exact) & (exact < cs.D455["max_z_m"])
    with np.errstate(all="ignore"):
        zw = np.where(finite, c.points(np.where(finite, exact, 1.0))[..., 2], np.nan)
    zf = np.where(finite, zw, 1e3)
    flat = ((maximum_filter(zf, 5) - minimum_filter(zf, 5)) < FLAT_MM / 1000) & \
        ~maximum_filter(_edges(exact, cs.D455["edge_step_m"]), 5)
    cap15 = cfg.RACK_15.base_t + 0.0005 + cfg.TUBE_15.length
    cap50 = cfg.RACK_50.base_t + 0.0005 + cfg.TUBE_50.length
    return {"table": flat & (np.abs(zw) < BAND_M),
            "rack_grid": flat & ((np.abs(zw - cfg.RACK_15.grid_z) < BAND_M) | (np.abs(zw - cfg.RACK_50.grid_z) < BAND_M)),
            "cap_tops": flat & ((np.abs(zw - cap15) < BAND_M) | (np.abs(zw - cap50) < BAND_M))}


def noise_check(m, d, n, seed=0, seeds_1280=1):
    """seeds_1280 > 1 (step 5 option, --noise-seeds): the two 1280 x 720 d455 entries ("d455", "d455 corner") pool
    seeds seed, seed+1, ... seed+K-1. Each seed draws a new static noise field and scale; its bias is removed per seed
    and the pixels of all seeds are pooled. A single seed gives few independent samples on the small classes (the
    noise is smoothed and 75 % static), so their RMS ratio spreads (step 5 finding)."""
    out = {}
    runs = [("d455", cs.d455_overhead_spec()), ("d455 corner", cs.d455_second_spec()),
            ("d455_t1", cs.d455_overhead_spec(noise="d455_t1")),
            ("d455_t0.1", cs.d455_overhead_spec(noise="d455_t0.1")),
            ("d455_s0.12", cs.d455_overhead_spec(noise="d455_s0.12")), ("d455 at 848", cs.d455_overhead_spec("848"))]
    for label, spec in runs:
        seeds = [seed + i for i in range(seeds_1280)] if label in ("d455", "d455 corner") else [seed]
        per_seed = []
        for sd in seeds:
            exact, frames, stream = static_frames(m, d, spec, n, seed=sd)
            model = stream._cams[0]["noise"]          # the check reads the model's own scale (truth, scoring only)
            per_seed.append((model.scale, np.stack([f.depth for f in frames]).astype(np.float64)))
            stream.close()
        p = model.p
        res = {"camera": spec.name, "noise": spec.noise, "size": list(spec.size), "f_px": round(model.f, 2),
               "seeds": seeds, "scale": round(per_seed[0][0], 5)}
        for name, mask in height_classes(spec, exact).items():
            z = exact[mask].astype(np.float64)
            Es = [D[:, mask] - z for _, D in per_seed]            # error per frame and pixel, per seed
            ok = np.logical_and.reduce([np.isfinite(E).all(axis=0) for E in Es])
            Es, z = [E[:, ok] for E in Es], z[ok]
            if Es[0].shape[1] < 50:
                res[name] = {"pixels": int(Es[0].shape[1]), "note": "too few flat pixels"}
                continue
            sigma = z ** 2 * p["subpixel_px"] / model.fb
            step = p["disparity_step_px"]
            sig_q = np.sqrt(sigma ** 2 + (z ** 2 / model.fb) ** 2 * step ** 2 / 12 + p["depth_unit_m"] ** 2 / 12)
            biases = [float(E.mean()) for E in Es]
            C = np.concatenate([E - bi for E, bi in zip(Es, biases)], axis=1)    # bias removed per seed, pooled
            rms = float(np.sqrt(np.mean(C ** 2)))
            temporal = float(np.sqrt(np.mean(C.var(axis=0, ddof=1)))) if C.shape[0] > 1 else None
            res[name] = {
                "pixels": int(Es[0].shape[1]), "z_m": round(float(z.mean()), 4),
                "bias_mm": round(biases[0] * 1000, 3),
                "bias_expected_mm": round((per_seed[0][0] - 1) * float(z.mean()) * 1000, 3),
                "rms_mm": round(rms * 1000, 3),
                "rms_model_mm": round(float(np.sqrt(np.mean(sig_q ** 2))) * 1000, 3),
                "sigma_formula_mm": round(float(np.sqrt(np.mean(sigma ** 2))) * 1000, 3),
                "rms_over_model": round(rms / float(np.sqrt(np.mean(sig_q ** 2))), 3),
                "temporal_sd_mm": None if temporal is None else round(temporal * 1000, 3),
                "temporal_expected_mm": round(math.sqrt(p["temporal_share"]) * float(np.sqrt(np.mean(sigma ** 2)))
                                              * 1000, 3),
                "mean_of_frames_rms_mm": round(float(np.sqrt(np.mean(C.mean(axis=0) ** 2))) * 1000, 3),
                "single_frame_outside_3mm": round(float(np.mean(np.abs(C) > 0.003)), 3)}
            if len(seeds) > 1:
                res[name]["rms_over_model_per_seed"] = [
                    round(float(np.sqrt(np.mean((E - bi) ** 2)) / np.sqrt(np.mean(sig_q ** 2))), 3)
                    for E, bi in zip(Es, biases)]
        out[label] = res
    return out


def seg_classes(m, info, spec, d, with_ids=False):
    r = mujoco.Renderer(m, height=spec.size[1], width=spec.size[0])
    r.enable_segmentation_rendering()
    r.update_scene(d, camera=spec.name)
    seg = r.render().copy()
    r.close()
    gid = np.where(seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg[..., 0], -1)
    names = np.array([m.geom(g).name or "" for g in range(m.ngeom)] + [""], dtype=object)
    tube_bodies = {m.body(t["name"]).id for t in info["tubes"]}
    clear, _ = cs.transparent_geoms(m)
    cls = np.full(m.ngeom + 1, "other", dtype=object)
    for g in range(m.ngeom):
        n, b = names[g], m.geom_bodyid[g]
        if g in set(clear.tolist()):
            cls[g] = "tube_shell_and_liquid"
        elif b in tube_bodies and n.endswith("_cap"):
            cls[g] = "cap"
        elif n == "table_top":
            cls[g] = "table"
        elif m.body(b).name.startswith(("r15_", "r50_")):
            cls[g] = "rack"
        elif m.body(b).name.startswith("gripper/") or m.body(b).name in (
                "base", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link",
                "wrist_3_link"):
            cls[g] = "robot"
        elif n == "floor":
            cls[g] = "floor"
    cls[m.ngeom] = "background"
    out = cls[np.where(gid >= 0, gid, m.ngeom)]
    return (out, gid) if with_ids else out


def expected_missing(m, spec, exact, gid, params):
    """Probability of no depth per pixel, from the model's documented rules (docs §5-§6) and its parameters, on the
    exact render (step 5; written here independently of the model's code):
      1                      outside [min-Z, max-Z] at the exact depth, or in the occlusion shadow / left invalid band
                             (left-right test: x_r = u - f B / z hidden by a pixel to its right, or x_r < 0)
      1 - (1 - c)(1 - e)     otherwise; c = clear_p[0] on clear plastic, glass_nan_p on glass, else 0 (the clear
                             outcome); e = edge_nan_p on an edge pixel, else 0 (independent draws)
    Left out (small): noise pushing a value across min-Z or max-Z, and see-through depths outside the range."""
    w, h = spec.size
    f = (h / 2) / math.tan(math.radians(spec.fovy_deg) / 2)
    fb = f * params["baseline_m"]
    mz = params["min_z_m_by_size"]
    min_z = mz.get(tuple(spec.size), max(mz.values()))
    with np.errstate(divide="ignore", invalid="ignore"):
        xr = np.arange(w, dtype=np.float64)[None, :] - fb / exact.astype(np.float64)
    xr[~np.isfinite(xr)] = np.inf
    right_min = np.full_like(xr, np.inf)
    right_min[:, :-1] = np.minimum.accumulate(xr[:, :0:-1], axis=1)[:, ::-1]
    certain = (right_min < xr - 1e-3) | (xr < 0) | ~np.isfinite(exact) | (exact < min_z) | (exact > params["max_z_m"])
    clear, _ = cs.transparent_geoms(m, params["glass_name"])
    clear_lut = np.zeros(m.ngeom + 1, bool)
    clear_lut[clear] = True
    glass_lut = np.zeros(m.ngeom + 1, bool)
    glass_lut[[g for g in clear if params["glass_name"] in (m.geom(g).name or "")]] = True
    idx = np.where(gid >= 0, gid, m.ngeom)
    c = np.where(glass_lut[idx], params["glass_nan_p"], np.where(clear_lut[idx], params["clear_p"][0], 0.0))
    e = np.where(_edges(exact, params["edge_step_m"]), params["edge_nan_p"], 0.0)
    return np.where(certain, 1.0, 1.0 - (1.0 - c) * (1.0 - e))


def missing_check(m, d, info, n, out_dir, seed=0):
    out = {}
    for spec in (cs.d455_overhead_spec(), cs.d455_second_spec()):
        exact, frames, stream = static_frames(m, d, spec, n, seed=seed)
        params = stream._cams[0]["noise"].p
        stream.close()
        cls, gid = seg_classes(m, info, spec, d, with_ids=True)
        expect = expected_missing(m, spec, exact, gid, params)
        nan = np.stack([np.isnan(f.depth) for f in frames])
        res = {}
        for k in ("tube_shell_and_liquid", "cap", "rack", "table", "robot", "floor", "background"):
            mask = cls == k
            if mask.sum():
                res[k] = {"pixels": int(mask.sum()), "no_depth_share": round(float(nan[:, mask].mean()), 4),
                          "expected_share": round(float(expect[mask].mean()), 4),
                          "ever_no_depth_share": round(float(nan[:, mask].any(axis=0).mean()), 4)}
        res["all"] = {"no_depth_share": round(float(nan.mean()), 4), "expected_share": round(float(expect.mean()), 4)}
        res["frames"] = n
        out[spec.name] = res
        _save_images(out_dir, spec.name, frames[0], exact)
    return out


def _save_images(out_dir, name, frame, exact):
    Image.fromarray(frame.rgb).save(out_dir / f"{name}_rgb.png")
    for tag, dep in (("depth", frame.depth), ("depth_exact", exact)):
        ok = np.isfinite(dep) & (dep < 3.0)
        lo, hi = np.percentile(dep[ok], [1, 99])
        g = np.clip((dep - lo) / max(1e-6, hi - lo), 0, 1)
        img = np.stack([g * 255, g * 255, g * 255], -1).astype(np.uint8)
        img[~np.isfinite(dep)] = (255, 0, 255)                   # no depth: magenta
        Image.fromarray(img).save(out_dir / f"{name}_{tag}.png")


def timing_check(m, d, seconds):
    specs = [cs.d455_overhead_spec(), cs.d455_second_spec(latency_s=0.035)]     # d455 model (step 5; was ideal)
    st = cs.CameraStream(m, specs)
    mujoco.mj_resetData(m, d)
    qadr = [m.jnt_qposadr[m.joint(j).id] for j in cfg.ARM_JOINTS]
    d.qpos[qadr] = cfg.HOME
    d.ctrl[[m.actuator(a).id for a in cfg.ARM_ACTUATORS]] = cfg.HOME
    mujoco.mj_forward(m, d)
    got = []
    while d.time < seconds:
        mujoco.mj_step(m, d)
        for f in st.poll(d):
            got.append((f, float(d.time)))
    st.close()
    out = {}
    dt = m.opt.timestep
    for s in specs:
        fr = [(f, t) for f, t in got if f.camera == s.name]
        seq = [f.seq for f, _ in fr]
        tc = np.array([f.t_capture for f, _ in fr])
        ideal_t = tc[0] + np.arange(len(fr)) / s.fps     # the schedule starts at the first capture
        out[s.name] = {
            "frames": len(fr), "expected_frames": int(math.floor((seconds - s.latency_s) * s.fps)) + 1,
            "seq_contiguous": seq == list(range(len(seq))),
            "capture_minus_schedule_ms": [round(float((tc - ideal_t).min()) * 1000, 3),
                                            round(float((tc - ideal_t).max()) * 1000, 3)],
            "frame_interval_ms": [round(float(np.diff(tc).min()) * 1000, 3), round(float(np.diff(tc).max()) * 1000, 3)],
            "latency_ms": sorted({round((f.t_ready - f.t_capture) * 1000, 6) for f, _ in fr}),
            "latency_spec_ms": round(s.latency_s * 1000, 6), "fps": s.fps, "noise": s.noise,
            "latency_max_err_s": float(max(abs(f.t_ready - f.t_capture - s.latency_s) for f, _ in fr)),
            "delivered_after_ready_ms": [round(min(t - f.t_ready for f, t in fr) * 1000, 3),
                                         round(max(t - f.t_ready for f, t in fr) * 1000, 3)],
            "physics_step_ms": dt * 1000,
            "ok": (seq == list(range(len(seq))) and -1e-9 <= float((tc - ideal_t).min()) and float((tc - ideal_t).max()) < dt + 1e-9
                   and all(-1e-9 <= t - f.t_ready < dt + 1e-9 for f, t in fr)
                   and all(abs(f.t_ready - f.t_capture - s.latency_s) < 1e-9 for f, _ in fr))}
    order = [(f.t_ready, f.camera) for f, _ in got]
    out["delivered_in_order"] = order == sorted(order)
    return out


def repro_check(m, d, seed=0, other_seed=1, n=5):
    spec = cs.d455_overhead_spec()
    _, a, sa = static_frames(m, d, spec, n, seed=seed)
    _, b, sb = static_frames(m, d, spec, n, seed=seed)
    _, c, sc = static_frames(m, d, spec, n, seed=other_seed)
    _, k1, sk = static_frames(m, d, cs.d455_second_spec(), n, seed=seed)
    for s in (sa, sb, sc, sk):
        s.close()

    def same(x, y):
        return bool(np.array_equal(np.isnan(x.depth), np.isnan(y.depth)) and
                    np.array_equal(np.nan_to_num(x.depth), np.nan_to_num(y.depth)) and np.array_equal(x.rgb, y.rgb))

    return {"seed": seed, "other_seed": other_seed, "frames": n,
            "hashes": {spec.name: [_frame_hash(f) for f in a], "d455_corner": [_frame_hash(f) for f in k1]},
            "other_seed_hashes": {spec.name: [_frame_hash(f) for f in c]},
            "same_seed_same_frames": all(same(x, y) for x, y in zip(a, b)),
            "other_seed_differs": not any(same(x, y) for x, y in zip(a, c)),
            "frames_differ_within_stream": not same(a[0], a[1]),
            "meta_keys": sorted({k for f in a for k in f.meta}), "meta": a[0].meta}


def cost_check(m, d, n):
    out = {}
    mujoco.mj_forward(m, d)
    for mode in cs.D455_MODES:
        for noise in ("ideal", "d455"):
            spec = cs.d455_overhead_spec(mode, noise=noise, latency_s=0.0)
            st = cs.CameraStream(m, [spec])
            times = []
            for k in range(n + 2):
                d.time = k / spec.fps + 1e-6
                t0 = time.perf_counter()
                st.poll(d)
                times.append(time.perf_counter() - t0)
            st.close()
            times = np.array(times[2:]) * 1000
            out[f"{mode}_{noise}"] = {"median_ms": round(float(np.median(times)), 1),
                                      "p90_ms": round(float(np.percentile(times, 90)), 1),
                                      "per_sim_second_at_30fps_s": round(float(np.median(times)) * spec.fps / 1000, 2)}
    out["machine"] = {"platform": platform.platform(), "processor": platform.processor(),
                      "load_average": [round(x, 2) for x in os.getloadavg()],
                      "other_python": _other_python()}
    return out


def _other_python():
    try:
        ps = subprocess.run(["ps", "-Ao", "pid,pcpu,command"], capture_output=True, text=True).stdout.splitlines()
    except OSError:
        return None
    me = os.getpid()
    return [" ".join(l.split()[:2] + [l.split()[2][-40:]]) for l in ps[1:]
            if "python" in l.lower() and str(me) != l.split()[0] and float(l.split()[1]) > 20.0]


def step2_module():
    """The step 2 camera_stream.py, from git, as a separate module (reference for the step 4 checks)."""
    import importlib.util
    import tempfile
    src = subprocess.run(["git", "-C", str(ROOT), "show", f"{STEP2_COMMIT}:sim/camera_stream.py"], capture_output=True,
                         text=True, check=True).stdout
    path = Path(tempfile.mkdtemp(prefix="t032_step2_")) / "camera_stream_step2.py"
    path.write_text(src)
    spec = importlib.util.spec_from_file_location("camera_stream_step2", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _frame_hash(f):
    import hashlib
    return hashlib.sha256(f.rgb.tobytes() + np.nan_to_num(f.depth, nan=-1.0).tobytes()
                          + np.isnan(f.depth).tobytes()).hexdigest()


def _moving_pose(m, d, k, n):
    """Frame k of n of the equality test's scene: the arm sweeps over the racks; a source tube is lifted 0.15 m
    for the middle third (a carried tube, and its empty hole)."""
    qadr = [m.jnt_qposadr[m.joint(j).id] for j in cfg.ARM_JOINTS]
    tq = m.jnt_qposadr[m.body_jntadr[m.body("tube_r15_src_1_2").id]]
    a = k / max(1, n - 1)
    d.qpos[:] = m.qpos0
    d.qpos[qadr] = np.array(cfg.HOME) + np.array([-1.6 + 3.2 * a, 0.5 * math.sin(6 * a), -0.6 * math.sin(4 * a),
                                                   0.3, 0.2, a])
    if 1 / 3 < a < 2 / 3:
        d.qpos[tq + 2] += 0.15
    mujoco.mj_forward(m, d)


def equality_check(m, d, n, fresh=5):
    """Step 4, as amended in step 5 (warm-up render): frames 1..n-1 of the new stream must equal the step 2 code's
    (a hash per frame, both step 2 streams must agree too); frame 0 must be the same in `fresh` new streams, each
    opened fresh. Frame 0 of the step 2 code is not repeatable (MuJoCo's first render), so it is only reported."""
    ref = step2_module()
    out = {"reference": f"sim/camera_stream.py at {STEP2_COMMIT}", "frames_per_case": n, "fresh_streams_frame0": fresh,
           "cases": {}}
    for mode in cs.D455_MODES:
        for cam in ("overhead", "corner"):
            def spec(mod):
                f = mod.d455_overhead_spec if cam == "overhead" else mod.d455_second_spec
                return f(mode, latency_s=0.0)
            ra, rb = ref.CameraStream(m, [spec(ref)], seed=0), ref.CameraStream(m, [spec(ref)], seed=0)
            news = [cs.CameraStream(m, [spec(cs)], seed=0) for _ in range(fresh)]
            new = news[0]
            rows, frame0 = [], []
            for k in range(n):
                _moving_pose(m, d, k, n)
                d.time = k / 30.0 + 1e-6
                fa, fb = ra.poll(d)[0], rb.poll(d)[0]
                if k == 0:
                    f0 = [st.poll(d)[0] for st in news]
                    frame0 = [_frame_hash(f) for f in f0]
                    fn = f0[0]
                    for st in news[1:]:
                        st.close()
                else:
                    fn = new.poll(d)[0]
                ha, hb, hn = _frame_hash(fa), _frame_hash(fb), _frame_hash(fn)
                row = {"seq": k, "new": hn[:16], "step2": ha[:16]}
                row["pass"] = (len(set(frame0)) == 1) if k == 0 else (hn == ha == hb)
                if ha != hb:
                    row["step2_second"] = hb[:16]
                    row["step2_self_diff_rgb_px"] = int((fa.rgb != fb.rgb).any(-1).sum())
                    row["step2_self_diff_depth_px"] = int((np.nan_to_num(fa.depth, nan=-1.0)
                                                           != np.nan_to_num(fb.depth, nan=-1.0)).sum())
                if hn != ha:
                    row["diff_to_first_rgb_px"] = int((fn.rgb != fa.rgb).any(-1).sum())
                    row["diff_to_first_depth_px"] = int((np.nan_to_num(fn.depth, nan=-1.0)
                                                         != np.nan_to_num(fa.depth, nan=-1.0)).sum())
                rows.append(row)
            for st in (ra, rb, new):
                st.close()
            later = rows[1:]
            out["cases"][f"{cam}_{mode}"] = {
                "frames_1_on_identical_to_step2": sum(r["pass"] for r in later), "frames_1_on": len(later),
                "frame0_same_in_fresh_streams": len(set(frame0)) == 1, "frame0_distinct_hashes": len(set(frame0)),
                "frame0_equals_a_step2_stream": rows[0]["new"] in (rows[0]["step2"], rows[0].get("step2_second")),
                "step2_self_disagreements": [r for r in rows if "step2_second" in r],
                "failures": [r for r in rows if not r["pass"]], "hashes": [r["new"] for r in rows]}
    out["ok"] = all(c["frames_1_on_identical_to_step2"] == c["frames_1_on"] and c["frame0_same_in_fresh_streams"]
                    for c in out["cases"].values())
    return out


def speed_check(m, seconds, repeats=2):
    """Before (step 2) and after (current), back to back, alternating: both D455 cameras, physics running."""
    ref = step2_module()
    qadr = [m.jnt_qposadr[m.joint(j).id] for j in cfg.ARM_JOINTS]
    act = [m.actuator(a).id for a in cfg.ARM_ACTUATORS]

    def run(mod):
        d = mujoco.MjData(m)
        d.qpos[qadr] = cfg.HOME
        d.ctrl[act] = cfg.HOME
        mujoco.mj_forward(m, d)
        st = mod.CameraStream(m, [mod.d455_overhead_spec(), mod.d455_second_spec()], seed=0)
        w0, c0, in_poll, frames = time.perf_counter(), time.process_time(), 0.0, 0
        while d.time < seconds:
            d.ctrl[act[0]] = cfg.HOME[0] + 1.2 * math.sin(d.time)
            mujoco.mj_step(m, d)
            t = time.perf_counter()
            frames += len(st.poll(d))
            in_poll += time.perf_counter() - t
        wall, cpu = time.perf_counter() - w0, time.process_time() - c0
        st.close()
        return {"frames": frames, "poll_ms_per_frame": round(in_poll / frames * 1000, 1),
                "cpu_ms_per_frame": round(cpu / frames * 1000, 1), "wall_s_per_sim_s": round(wall / seconds, 2)}
    out = {"label": "indicative: shared machine, other agents running", "sim_s": seconds,
           "load_before": [round(x, 2) for x in os.getloadavg()], "runs": []}
    for _ in range(repeats):
        for name, mod in (("step2", ref), ("step4", cs)):
            out["runs"].append({"code": name, **run(mod)})
    out["load_after"] = [round(x, 2) for x in os.getloadavg()]
    out["other_python"] = _other_python()
    for key in ("poll_ms_per_frame", "cpu_ms_per_frame", "wall_s_per_sim_s"):
        a = [r[key] for r in out["runs"] if r["code"] == "step2"]
        b = [r[key] for r in out["runs"] if r["code"] == "step4"]
        out[f"speedup_{key}"] = round(float(np.median(a)) / float(np.median(b)), 2)
    return out


def main_step4(out_dir, args):
    n = int(args[args.index("--eq-frames") + 1]) if "--eq-frames" in args else 60
    secs = float(args[args.index("--speed-s") + 1]) if "--speed-s" in args else 2.0
    m, _ = cell.build_cell()
    d = mujoco.MjData(m)
    res = {"task": "T032 step 4", "evidence": "development check (not evidence)",
           "versions": {"mujoco": mujoco.__version__, "numpy": np.__version__, "python": platform.python_version()}}
    for name, fn in (("equality", lambda: equality_check(m, d, n)), ("speed", lambda: speed_check(m, secs))):
        t0 = time.perf_counter()
        res[name] = fn()
        brief = {k: v for k, v in res[name].items() if k != "cases"}
        if name == "equality":
            brief["cases"] = {k: {kk: vv for kk, vv in v.items() if kk != "hashes"} for k, v in res[name]["cases"].items()}
        print(f"{name}: {time.perf_counter() - t0:.1f} s", flush=True)
        print(json.dumps(brief, indent=1)[:6000], flush=True)
    (out_dir / "camera_check_step4.json").write_text(json.dumps(res, indent=1))
    print(f"written {out_dir / 'camera_check_step4.json'}")


def main():
    args = sys.argv[1:]
    if not args or args[0].startswith("-"):
        print(__doc__)   # the first argument is the output folder; an option there would become a folder name
        sys.exit(2)
    out_dir = Path(args[0])
    out_dir.mkdir(parents=True, exist_ok=True)
    if "--step4" in args:
        return main_step4(out_dir, args)
    quick = "--quick" in args
    n = int(args[args.index("--frames") + 1]) if "--frames" in args else (6 if quick else 30)
    seed = int(args[args.index("--seed") + 1]) if "--seed" in args else 0
    other = int(args[args.index("--other-seed") + 1]) if "--other-seed" in args else seed + 1
    only = args[args.index("--only") + 1].split(",") if "--only" in args else None
    noise_seeds = int(args[args.index("--noise-seeds") + 1]) if "--noise-seeds" in args else 1
    m, info = cell.build_cell()
    d = mujoco.MjData(m)
    qadr = [m.jnt_qposadr[m.joint(j).id] for j in cfg.ARM_JOINTS]
    d.qpos[qadr] = cfg.HOME                       # the arm at home: the static scene of the noise and missing checks
    mujoco.mj_forward(m, d)
    commit = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = bool(subprocess.run(["git", "-C", str(ROOT), "status", "--porcelain", "--", "sim", "tools", "supervisor"],
                                capture_output=True, text=True).stdout.strip())
    res = {"task": "T032 camera check", "frames": n, "quick": quick, "only": only, "seed": seed, "other_seed": other,
           "noise_seeds": noise_seeds,
           "command": " ".join([sys.executable] + sys.argv), "git_commit": commit, "git_dirty": dirty,
           "versions": {"mujoco": mujoco.__version__, "numpy": np.__version__, "python": platform.python_version()},
           "params": {k: ({f"{kk[0]}x{kk[1]}": vv for kk, vv in v.items()} if isinstance(v, dict)
                          else list(v) if isinstance(v, tuple) else v) for k, v in cs.D455.items()}}
    started = time.perf_counter()
    for name, fn in (("calibration", lambda: calib_check(m, d)), ("noise", lambda: noise_check(m, d, n, seed, noise_seeds)),
                     ("missing", lambda: missing_check(m, d, info, max(5, n // 3), out_dir, seed)),
                     ("reproducible", lambda: repro_check(m, d, seed, other)),
                     ("timing", lambda: timing_check(m, mujoco.MjData(m), 1.0 if quick else 3.0)),
                     ("cost", lambda: cost_check(m, d, 5 if quick else 15))):
        if only is not None and name not in only:
            continue
        t0 = time.perf_counter()
        if name in ("calibration", "noise", "missing", "reproducible", "cost"):
            d.qpos[qadr] = cfg.HOME
            mujoco.mj_forward(m, d)
        res[name] = fn()
        print(f"{name}: {time.perf_counter() - t0:.1f} s", flush=True)
        print(json.dumps(res[name], indent=1)[:4000], flush=True)
    res["wall_s"] = round(time.perf_counter() - started, 1)
    (out_dir / "camera_check.json").write_text(json.dumps(res, indent=1))
    print(f"written {out_dir / 'camera_check.json'}")


if __name__ == "__main__":
    main()
