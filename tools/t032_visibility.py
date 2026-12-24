"""T032 step 3 development check: how long each rack slot and each part of the table stays hidden from the live
D455 cameras (behind the arm, the gripper or the tube it carries) during real jobs.

Usage:
  .venv/bin/python tools/t032_visibility.py <output directory> --job JOB --cameras overhead|both
  .venv/bin/python tools/t032_visibility.py <output directory> --all [--procs 3]     # every job and camera set
  .venv/bin/python tools/t032_visibility.py <output directory> --report             # tables and heat maps only

Jobs (recorded cases, replayed exactly with tools/t014_render_compare.replay and compared with their records):
  clean15     V2-15 clean job 0 (benchmark/runs/20261209-2040-T023-V2-15): 10 transfers of 15 mL tubes
  clean50     V2-50 clean job 0 (benchmark/runs/20261209-2040-T023-V2-50): 10 transfers of 50 mL tubes
  moved       V2 moved 13 (benchmark/runs/20261209-1930-T023-V2; the T027 clip): r50_dst moved after 8 transfers
  slip_carry  V2 slip_carry 33 (same run; the T027 clip): the grip weakens during the carry

Camera sets: "overhead" builds the cell with cell_config.D455_OVERHEAD_ENABLED only; "both" with
D455_OVERHEAD_ENABLED and D455_CORNER_ENABLED. The flags add cameras only, so the physics is the same: each replay is
compared with its record (every recorded field, exactly), and the overhead camera's hidden frames of the two sets are
compared with each other.

Evidence type: development check (not evidence; D36). Visibility is geometric and is scoring truth only: each D455
camera (its mount and lens from its CameraSpec, at its 30 fps frame times in simulated time) renders the simulator's
segmentation, without noise. Nothing here reaches the controller or the supervisor; the hook only reads the state.

Rule (HIDDEN_SHARE): an element is hidden in a frame when more than half of its sample points are covered, that is
when the camera's pixel at the point shows the robot (arm or gripper) or a tube being carried (its base more than
CARRIED_Z_M above the table). A point outside the image counts as covered.
  slot        the slot's top disc: the cap top (cap radius) if a tube is seated in it, else the hole at the rack's
              grid top (hole radius); about 50 points on a square grid inside the disc. Rack poses and occupancy come
              from the simulator (scoring truth), so a moved rack's slots move with it.
  table cell  2.5 cm x 2.5 cm, 3 x 3 points, at the table (z = 0) or, inside a rack's footprint, at its cap-top height.
              Cells within BASE_R_M of the robot base are under the robot all the time and are left out.
A hidden spell lasts from the first hidden frame to the next visible frame (frames are 1/30 s apart); with two cameras
an element is hidden only in frames where it is hidden from both.
"""
import hashlib
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402

JOBS = {"clean15": ("V2-15", "clean", 0), "clean50": ("V2-50", "clean", 0),
        "moved": ("V2", "moved", 13), "slip_carry": ("V2", "slip_carry", 33)}
EXTRA_RUNS = {"V2-15": "benchmark/runs/20261209-2040-T023-V2-15", "V2-50": "benchmark/runs/20261209-2040-T023-V2-50"}
SETS = ("overhead", "both")
JOB_RACKS = {"clean15": ["r15_dst", "r15_src"], "clean50": ["r50_dst", "r50_src"], "moved": ["r50_dst", "r50_src"],
             "slip_carry": ["r50_dst", "r50_src"]}      # the source and destination racks of each job
HIDDEN_SHARE = 0.5         # hidden when MORE than this share of the element's points is covered
CARRIED_Z_M = 0.03         # a tube whose base is this far above the table is lifted (being carried)
CELL_M = 0.025
BASE_R_M = 0.12            # table cells this close to the robot base's axis are left out (always under the robot)
WORK_R_M = 0.25            # also reported: cells farther than this from the base (under the shoulder and upper arm
                           # inside it; no labware is placed there)
DISC_GRID = 9              # square grid of DISC_GRID x DISC_GRID over the disc's bounding square (about 57 inside)
THRESHOLDS_S = (1.0, 2.0, 5.0)


# --- the recorder (scoring only) ------------------------------------------------------------------------------
class Visibility:
    """Called after every physics step (Executor.on_step). At each camera's frame times it renders the
    segmentation and records, per slot and per table cell, whether the element is hidden."""

    def __init__(self, model, specs, info):
        import mujoco
        from agent_id import CameraCalib
        self.mj, self.m, self.specs = mujoco, model, list(specs)
        self.cams = []
        for s in self.specs:
            r = mujoco.Renderer(model, height=s.size[1], width=s.size[0])
            r.enable_segmentation_rendering()
            self.cams.append({"spec": s, "r": r, "calib": CameraCalib.from_mount(s.pos, s.target, s.fovy_deg, s.size,
                                                                                 s.roll_deg)})
        self.fps = self.specs[0].fps
        assert all(s.fps == self.fps for s in self.specs), "the cameras run at one rate (synchronised)"
        self.next, self.last_t, self.segment = 0.0, -1.0, 0
        robot_root = model.body("base").id
        self.robot_geom = np.array([model.body_rootid[model.geom_bodyid[g]] == robot_root
                                    for g in range(model.ngeom)] + [False])
        self.tubes = [t["name"] for t in info["tubes"]]
        self.tube_body = np.array([model.body(n).id for n in self.tubes])
        self.tube_of_geom = np.full(model.ngeom + 1, -1)
        for k, b in enumerate(self.tube_body):
            self.tube_of_geom[np.nonzero(model.geom_bodyid == b)[0]] = k
        self.racks = [(name, model.body(name).id, rt) for name, (rt, _, _) in cfg.RACKS.items()]
        self.slots = [(name, i, j) for name, _, rt in self.racks for i in range(rt.nx) for j in range(rt.ny)]
        g = (np.arange(DISC_GRID) + 0.5) / DISC_GRID * 2 - 1
        gx, gy = np.meshgrid(g, g)
        inside = gx ** 2 + gy ** 2 <= 1.0
        self.disc = np.stack([gx[inside], gy[inside]], 1)              # unit disc samples
        n = int(round(2 * cfg.TABLE_HALF[0] / CELL_M))
        self.n_cells = n
        c = -cfg.TABLE_HALF[0] + (np.arange(n) + 0.5) * CELL_M
        self.cell_xy = np.stack(np.meshgrid(c, c, indexing="ij"), -1).reshape(-1, 2)   # [ix * n + iy] = (x, y)
        o = (np.arange(3) - 1) * CELL_M / 3
        self.cell_off = np.stack(np.meshgrid(o, o, indexing="ij"), -1).reshape(-1, 2)
        self.cell_used = np.hypot(self.cell_xy[:, 0], self.cell_xy[:, 1]) > BASE_R_M
        self.t, self.seg_id, self.phase = [], [], []
        self.slot_hidden = [[] for _ in self.cams]
        self.cell_hidden = [[] for _ in self.cams]
        self.slot_share = [[] for _ in self.cams]
        self.job = None

    def close(self):
        for c in self.cams:
            c["r"].close()

    def __call__(self, d):
        if d.time < self.last_t - 1e-9:           # a new job in the same case: its clock restarts
            self.segment += 1
            self.next = 0.0
        self.last_t = d.time
        if d.time + 1e-9 < self.next:
            return
        self.next = self.next + 1.0 / self.fps if self.next > 0 else float(d.time) + 1.0 / self.fps
        self._frame(d)

    def _points(self, d):
        """World sample points of every slot and every table cell at this instant (truth: scoring only)."""
        tube_pos = d.xpos[self.tube_body]
        seated = tube_pos[:, 2] < CARRIED_Z_M
        pts, heights = [], {}
        for name, bid, rt in self.racks:
            p, R = d.xpos[bid], d.xmat[bid].reshape(3, 3)
            heights[name] = (p, R, rt)
            for i in range(rt.nx):
                for j in range(rt.ny):
                    local = np.array([(i - (rt.nx - 1) / 2) * rt.pitch, (j - (rt.ny - 1) / 2) * rt.pitch, 0.0])
                    centre = p + R @ local
                    near = seated & (np.hypot(tube_pos[:, 0] - centre[0], tube_pos[:, 1] - centre[1]) < 0.4 * rt.pitch)
                    if near.any():
                        k = int(np.nonzero(near)[0][0])
                        z, r = tube_pos[k, 2] + rt.tube.length, rt.tube.cap_od / 2
                    else:
                        z, r = p[2] + rt.grid_z, rt.hole / 2
                    xy = centre[:2] + r * self.disc
                    pts.append(np.column_stack([xy, np.full(len(xy), z)]))
        slot_pts = np.stack(pts)                                         # (slots, k, 3)
        cz = np.zeros(len(self.cell_xy))
        for name, (p, R, rt) in heights.items():                        # cells inside a rack's footprint
            loc = (np.column_stack([self.cell_xy - p[:2], np.zeros(len(cz))]) @ R)[:, :2]
            half = np.array(rt.size_xy) / 2
            inside = (np.abs(loc) <= half).all(axis=1)
            cz[inside] = p[2] + rt.base_t + 0.0005 + rt.tube.length
        cell_pts = np.concatenate([np.repeat(self.cell_xy[:, None, :], len(self.cell_off), 1) + self.cell_off[None],
                                   np.repeat(cz[:, None, None], len(self.cell_off), 1)], axis=2)
        return slot_pts, cell_pts, seated

    def _frame(self, d):
        slot_pts, cell_pts, seated = self._points(d)
        occl = self.robot_geom.copy()
        lifted = np.nonzero(~seated)[0]
        if len(lifted):
            occl[:-1] |= np.isin(self.tube_of_geom[:-1], lifted)
        for ci, c in enumerate(self.cams):
            c["r"].update_scene(d, camera=c["spec"].name)
            seg = c["r"].render()
            gid = np.where(seg[..., 1] == int(self.mj.mjtObj.mjOBJ_GEOM), seg[..., 0], -1)
            covered_img = occl[np.where(gid >= 0, gid, len(occl) - 1)]
            for pts, store, share_store in ((slot_pts, self.slot_hidden[ci], self.slot_share[ci]),
                                            (cell_pts, self.cell_hidden[ci], None)):
                cov = self._covered(c, covered_img, pts.reshape(-1, 3)).reshape(pts.shape[:2])
                share = cov.mean(axis=1)
                store.append(share > HIDDEN_SHARE)
                if share_store is not None:
                    share_store.append(share.astype(np.float16))
        self.t.append(float(d.time))
        self.seg_id.append(self.segment)
        self.phase.append(self.job.watch.phase if self.job is not None else None)

    @staticmethod
    def _covered(c, covered_img, P):
        cal = c["calib"]
        C = (P - cal.pos) @ cal.rot
        z = -C[:, 2]
        u = np.rint(cal.cx + cal.f * C[:, 0] / z).astype(np.int64)
        v = np.rint(cal.cy - cal.f * C[:, 1] / z).astype(np.int64)
        ok = (z > 0) & (u >= 0) & (u < cal.w) & (v >= 0) & (v < cal.h)
        out = np.ones(len(P), bool)                                   # outside the image: not seen
        out[ok] = covered_img[v[ok], u[ok]]
        return out


# --- one job with one camera set ------------------------------------------------------------------------------
def run_one(out_dir, job_name, cam_set):
    cfg.D455_OVERHEAD_ENABLED = True
    cfg.D455_CORNER_ENABLED = cam_set == "both"
    import camera_stream as cs
    import t008_study as t8
    import t014_render_compare as t14
    from planner import Planner
    from t002_cell_check import check_gripper_calibration
    from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip

    t14.RUNS.update(EXTRA_RUNS)
    work = out_dir / f"{job_name}_{cam_set}"
    work.mkdir(parents=True, exist_ok=True)
    cell = GravCell(work)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    specs = [cs.d455_overhead_spec(noise="ideal")] + ([cs.d455_second_spec(noise="ideal")] if cam_set == "both" else [])
    vis = Visibility(cell.model, specs, cell.info)
    saved = t8.new_job

    def new_job(c, cond, extra_shift=None):
        job = saved(c, cond, extra_shift)
        vis.job = job
        job.ex.on_step.append(vis)
        return job
    t8.new_job = new_job
    started = time.perf_counter()
    try:
        study, kind, index = JOBS[job_name]
        rep = t14.replay(cell, study, kind, index)
    finally:
        t8.new_job = saved
        vis.close()
    tape = rep["tape"]
    qhash = hashlib.sha256(np.asarray(tape.qpos).tobytes()).hexdigest() if tape and tape.qpos else None
    np.savez_compressed(work / "hidden.npz", t=np.array(vis.t), segment=np.array(vis.seg_id),
                        phase=np.array([p or "" for p in vis.phase]),
                        **{f"slot_{ci}": np.array(vis.slot_hidden[ci]) for ci in range(len(vis.cams))},
                        **{f"slotshare_{ci}": np.array(vis.slot_share[ci]) for ci in range(len(vis.cams))},
                        **{f"cell_{ci}": np.array(vis.cell_hidden[ci]) for ci in range(len(vis.cams))})
    row = rep["row"]
    meta = {"job": job_name, "cameras": cam_set, "study": study, "kind": kind, "index": index,
            "camera_names": [s.name for s in specs], "fps": vis.fps, "frames": len(vis.t),
            "sim_s": round(vis.t[-1] - vis.t[0], 3) if vis.t else 0, "segments": int(max(vis.seg_id) + 1) if vis.t else 0,
            "replay_check": rep["check"]["status"], "setup_check": rep["settings"]["setup_check"]["status"],
            "replay_diffs": rep["check"].get("diffs"), "tape_qpos_sha256": qhash,
            "placements": [{"tube": x.get("tube"), "placed_at": x.get("placed_at"), "outcome": x.get("outcome")}
                           for x in row.get("transfers", [])] or {"tube": row.get("tube"),
                                                                  "placed_at": row.get("placed_at"),
                                                                  "outcome": row.get("outcome")},
            "slots": [list(s) for s in vis.slots], "cells_n": vis.n_cells, "cell_used": vis.cell_used.tolist(),
            "wall_s": round(time.perf_counter() - started, 1)}
    (work / "meta.json").write_text(json.dumps(meta, indent=1, default=float))
    print(f"{job_name} {cam_set}: replay {meta['replay_check']}, setup {meta['setup_check']}, frames {meta['frames']}, "
          f"sim {meta['sim_s']} s, wall {meta['wall_s']} s", flush=True)
    return meta


# --- statistics and report ------------------------------------------------------------------------------------
def longest_runs(H, seg, dt):
    """H: (frames, elements) bool. Per element: the longest hidden spell (s) and the frame index it starts at."""
    n, k = H.shape
    best = np.zeros(k)
    start_of_best = np.full(k, -1)
    run = np.zeros(k)
    start = np.zeros(k, int)
    for f in range(n):
        if f > 0 and seg[f] != seg[f - 1]:
            run[:] = 0
        h = H[f]
        start = np.where(h & (run == 0), f, start)
        run = np.where(h, run + 1, 0)
        better = run * dt > best
        best = np.where(better, run * dt, best)
        start_of_best = np.where(better, start, start_of_best)
    return best, start_of_best


def stats(longest):
    return {"max_s": round(float(longest.max()), 3), "p95_s": round(float(np.percentile(longest, 95)), 3),
            "median_s": round(float(np.median(longest)), 3),
            **{f"share_over_{t:g}s": round(float(np.mean(longest > t)), 4) for t in THRESHOLDS_S},
            "share_ever_hidden": round(float(np.mean(longest > 0)), 4), "n": int(len(longest))}


def analyse(out_dir):
    res = {}
    for job in JOBS:
        res[job] = {}
        metas = {s: json.loads((out_dir / f"{job}_{s}" / "meta.json").read_text()) for s in SETS
                 if (out_dir / f"{job}_{s}" / "meta.json").exists()}
        data = {s: np.load(out_dir / f"{job}_{s}" / "hidden.npz") for s in metas}
        if "overhead" in data and "both" in data:
            a, b = data["overhead"], data["both"]
            res[job]["same_physics"] = {
                "records_matched": all(metas[s]["replay_check"] == "matched" for s in metas),
                "tape_qpos_equal": metas["overhead"]["tape_qpos_sha256"] == metas["both"]["tape_qpos_sha256"],
                "placements_equal": metas["overhead"]["placements"] == metas["both"]["placements"],
                "overhead_frames_equal": bool(np.array_equal(a["t"], b["t"]) and
                                              np.array_equal(a["slot_0"], b["slot_0"]) and
                                              np.array_equal(a["cell_0"], b["cell_0"]))}
        for s, z in data.items():
            meta = metas[s]
            dt = 1.0 / meta["fps"]
            ncam = len(meta["camera_names"])
            slot_h = np.logical_and.reduce([z[f"slot_{c}"] for c in range(ncam)])
            cell_h = np.logical_and.reduce([z[f"cell_{c}"] for c in range(ncam)])
            used = np.array(meta["cell_used"])
            sl, s_start = longest_runs(slot_h, z["segment"], dt)
            cl, _ = longest_runs(cell_h[:, used], z["segment"], dt)
            n_c = meta["cells_n"]
            cc = -cfg.TABLE_HALF[0] + (np.arange(n_c) + 0.5) * CELL_M
            r_cell = np.hypot(*np.meshgrid(cc, cc, indexing="ij")).ravel()[used]
            racks = [x[0] for x in meta["slots"]]
            job_racks = JOB_RACKS[job]
            in_job = np.array([r in job_racks for r in racks])
            worst = np.argsort(-sl)[:8]
            res[job][s] = {
                "cameras": meta["camera_names"], "frames": meta["frames"], "sim_s": meta["sim_s"],
                "replay_check": meta["replay_check"], "setup_check": meta["setup_check"],
                "slots_all": stats(sl), "slots_job_racks": {"racks": job_racks, **stats(sl[in_job])},
                "table_cells": stats(cl), f"table_cells_beyond_{WORK_R_M:g}m": stats(cl[r_cell > WORK_R_M]),
                "worst_slots": [{"slot": meta["slots"][k], "longest_s": round(float(sl[k]), 3),
                                 "starts_t": round(float(z["t"][s_start[k]]), 3) if s_start[k] >= 0 else None,
                                 "phase_at_start": str(z["phase"][s_start[k]]) if s_start[k] >= 0 else None}
                                for k in worst if sl[k] > 0],
                "per_camera_slots": {meta["camera_names"][c]: stats(longest_runs(z[f"slot_{c}"], z["segment"], dt)[0])
                                     for c in range(ncam)}}
            cmap = np.full(meta["cells_n"] ** 2, np.nan)
            cmap[used] = cl
            res[job][s]["_cell_map"] = cmap
    return res


SEQ = [(0.25, "#cce3fd"), (0.5, "#84b9f3"), (1.0, "#338ced"), (2.0, "#2370cd"), (5.0, "#1757ac"),
       (float("inf"), "#0e3d7e")]          # sequential blue (dataviz reference palette), light = short
NEVER = "#ffffff"


def _rgb(h):
    return tuple(int(h[i:i + 2], 16) for i in (1, 3, 5))


def heat_maps(res, path):
    from PIL import Image, ImageDraw, ImageFont
    px, pad, head = 6, 28, 58                     # px per cell
    n = int(round(2 * cfg.TABLE_HALF[0] / CELL_M))
    W = n * px
    cols, rows = len(SETS), len(JOBS)
    legend_h = 70
    img = Image.new("RGB", (pad + cols * (W + pad), head + rows * (W + pad + 22) + legend_h), "white")
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.load_default(size=14)
        small = ImageFont.load_default(size=12)
    except TypeError:
        font = small = ImageFont.load_default()
    ink, ink2 = (30, 30, 30), (90, 90, 90)
    dr.text((pad, 8), "Longest time each 2.5 cm table cell stays hidden from the D455 cameras", fill=ink, font=font)
    dr.text((pad, 28), "(behind the robot or a carried tube). Table seen from above: +x up, +y left; grey: robot base; "
            "boxes: nominal racks", fill=ink2, font=small)
    for r, job in enumerate(JOBS):
        for c, s in enumerate(SETS):
            if s not in res[job]:
                continue
            x0, y0 = pad + c * (W + pad), head + r * (W + pad + 22) + 18
            label = {"overhead": "overhead camera", "both": "overhead + corner camera"}[s]
            st = res[job][s]["table_cells"]
            dr.text((x0, y0 - 17), f"{job}, {label}: max {st['max_s']:.1f} s, >1 s {st['share_over_1s'] * 100:.1f} %",
                    fill=ink, font=small)
            cmap = res[job][s]["_cell_map"].reshape(n, n)
            for ix in range(n):
                for iy in range(n):
                    v = cmap[ix, iy]
                    if np.isnan(v):
                        colour = (200, 200, 200)
                    elif v <= 0:
                        colour = _rgb(NEVER)
                    else:
                        colour = _rgb(next(h for t, h in SEQ if v <= t))
                    # image: x (table +x) upwards, y (table +y) to the left, as seen from above with +x away
                    u = x0 + (n - 1 - iy) * px
                    v_ = y0 + (n - 1 - ix) * px
                    dr.rectangle([u, v_, u + px - 1, v_ + px - 1], fill=colour)
            dr.rectangle([x0 - 1, y0 - 1, x0 + W, y0 + W], outline=(150, 150, 150))
            for name, (rt, centre, _) in cfg.RACKS.items():          # nominal rack outlines
                hx, hy = rt.size_xy[0] / 2, rt.size_xy[1] / 2
                corners = [(centre[0] + sx * hx, centre[1] + sy * hy) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
                pts = [(x0 + (cfg.TABLE_HALF[0] - y) / CELL_M * px, y0 + (cfg.TABLE_HALF[0] - x) / CELL_M * px)
                       for x, y in corners]
                dr.polygon(pts, outline=ink2)
                dr.text((pts[0][0] + 2, pts[0][1] + 2), name, fill=ink2, font=small)
    ly = img.height - legend_h + 10
    x = pad
    dr.text((x, ly), "longest hidden spell:", fill=ink, font=small)
    x += 140
    prev = 0.0
    for t, h in [(0.0, NEVER)] + SEQ:
        dr.rectangle([x, ly, x + 18, ly + 14], fill=_rgb(h), outline=(150, 150, 150))
        txt = "never" if t == 0.0 else (f"> {prev:g} s" if t == float("inf") else f"{prev:g}-{t:g} s")
        dr.text((x + 22, ly), txt, fill=ink, font=small)
        x += 30 + 8 * len(txt)
        prev = t if t != float("inf") else prev
    img.save(path)


def report(out_dir):
    res = analyse(out_dir)
    png = out_dir / "t032_visibility_heatmap.png"
    heat_maps(res, png)
    clean = {j: {s: ({k: v for k, v in x.items() if not k.startswith("_")} if isinstance(x, dict) else x)
                 for s, x in r.items()} for j, r in res.items()}
    out = {"task": "T032 step 3", "evidence": "development check (not evidence)",
           "rule": {"hidden_share": HIDDEN_SHARE, "carried_z_m": CARRIED_Z_M, "cell_m": CELL_M, "base_r_m": BASE_R_M,
                    "work_r_m": WORK_R_M,
                    "disc_points": int(DISC_GRID ** 2 * math.pi / 4), "frame_rate": 30},
           "jobs": {j: list(v) for j, v in JOBS.items()}, "results": clean, "heat_map": str(png)}
    (out_dir / "visibility.json").write_text(json.dumps(out, indent=1, default=float))
    for job, r in clean.items():
        if "same_physics" in r:
            print(f"{job}: same physics {r['same_physics']}")
        for s in SETS:
            if s not in r:
                continue
            x = r[s]
            for key in ("slots_all", "slots_job_racks", "table_cells", f"table_cells_beyond_{WORK_R_M:g}m"):
                st = x[key]
                print(f"  {job:10s} {s:8s} {key:24s} max {st['max_s']:6.2f}  p95 {st['p95_s']:6.2f}  "
                      f">1s {st['share_over_1s']:.3f}  >2s {st['share_over_2s']:.3f}  >5s {st['share_over_5s']:.3f}"
                      f"  ever {st['share_ever_hidden']:.3f}  n {st['n']}")
            print(f"    worst: {x['worst_slots'][:4]}")
    print(f"heat map: {png}")


def main():
    args = sys.argv[1:]
    if not args or args[0].startswith("--"):
        sys.exit(__doc__)
    out_dir = Path(args[0]).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    if "--report" in args:
        return report(out_dir)
    if "--all" in args:
        procs = int(args[args.index("--procs") + 1]) if "--procs" in args else 3
        procs = min(procs, 3)                     # the machine is shared (docs/live-monitoring.md, rule 6)
        todo = [(j, s) for j in JOBS for s in SETS]
        running = []
        while todo or running:
            while todo and len(running) < procs:
                j, s = todo.pop(0)
                log = open(out_dir / f"{j}_{s}.log", "w")
                running.append((subprocess.Popen([sys.executable, __file__, str(out_dir), "--job", j, "--cameras", s],
                                                 stdout=log, stderr=subprocess.STDOUT), j, s, log))
            time.sleep(2)
            for item in list(running):
                if item[0].poll() is not None:
                    item[3].close()
                    print(f"done {item[1]} {item[2]}: exit {item[0].returncode}", flush=True)
                    running.remove(item)
        return report(out_dir)
    job = args[args.index("--job") + 1]
    cam_set = args[args.index("--cameras") + 1]
    if job not in JOBS or cam_set not in SETS:
        sys.exit(__doc__)
    run_one(out_dir, job, cam_set)


if __name__ == "__main__":
    main()
