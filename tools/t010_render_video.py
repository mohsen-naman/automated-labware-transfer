"""T010 render: MuJoCo videos of the supervised cell for the article.

Usage: .venv/bin/python tools/t010_render_video.py <run directory> [--quick]
(--quick renders 2 transfers and one recovery clip, for development only.)

Replays the T007 supervisor (tools/t007_recovery_check.py, same code and faults) and records
frames from the fixed `overview` camera, then encodes each clip to H.264 MP4 with Blender's
bundled FFmpeg (tools/encode_video.py). Evidence type: rendered media from a simulation run.
Plain MuJoCo rendering, not the planned photorealistic Blender render.

Clips:
  hero.mp4          the full clean job, all 36 tubes, 8x speed
  spare_slot.mp4    blocked destination: the tube goes to the spare rack (blocked_15), 2x speed
  slip_regrasp.mp4  50 mL slip in the lift: put back, look, regrasp, place (slip_lift_50), 2x speed
  shifted_rack.mp4  shifted destination rack, corrected from the camera (shifted_dst_15), 2x speed
Each clip also gets a poster image (its middle frame, JPEG). Frames are deleted after encoding.
Writes render_manifest.json: per clip, frames, fps, speed, simulated seconds, outcome, size, SHA-256.
"""
import hashlib
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import cell_config as cfg  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip  # noqa: E402
from t004_transfer_check import PAIRS  # noqa: E402

BLENDER = "/Applications/Blender.app/Contents/MacOS/Blender"
FPS = 30
SIZE = (1280, 720)
CAMERA = "overview"
JPEG_QUALITY = 92


class Recorder:
    """Saves a frame from the overview camera every `speed / FPS` simulated seconds."""

    def __init__(self, cell, job, folder, speed):
        self.cell, self.job, self.folder, self.dt = cell, job, folder, speed / FPS
        folder.mkdir(parents=True, exist_ok=True)
        self.renderer = mujoco.Renderer(cell.model, height=SIZE[1], width=SIZE[0])
        self.cam = cell.model.camera(CAMERA).id
        self.n, self.next_t, self.t0 = 0, job.d.time, job.d.time
        step = job.ex.step

        def recorded(n=1):
            for _ in range(n):
                step(1)
                if job.d.time >= self.next_t:
                    self.frame()
                    self.next_t += self.dt
        job.ex.step = recorded

    def frame(self):
        self.renderer.update_scene(self.job.d, camera=self.cam)
        Image.fromarray(self.renderer.render()).save(self.folder / f"f{self.n:05d}.jpg", quality=JPEG_QUALITY)
        self.n += 1

    def close(self):
        self.renderer.close()


def encode(folder, out, poster):
    frames = sorted(folder.glob("f*.jpg"))
    shutil.copy(frames[len(frames) // 2], poster)
    r = subprocess.run([BLENDER, "-b", "--factory-startup", "--python", str(ROOT / "tools" / "encode_video.py"), "--",
                        str(folder), str(out), str(FPS), "MEDIUM"], capture_output=True, text=True)
    if not out.exists():
        raise RuntimeError("encoding failed: " + (r.stdout + r.stderr)[-800:])
    shutil.rmtree(folder)
    return len(frames)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def clip_clean(cell, out, quick):
    job = t7.new_job(cell)
    rec = Recorder(cell, job, out / "_frames_hero", 8.0)
    q, _ = job.start()
    log = []
    for src, dst in PAIRS:
        rt = cfg.RACKS[src][0]
        for i in range(rt.nx):
            for j in range(rt.ny):
                if quick and len(log) >= 2:
                    break
                res, q = t7.transfer(job, src, dst, (i, j), q)
                log.append(res["outcome"] == "placed" and bool(res.get("seated")))
    job.park(q, "final")
    sim_s = job.d.time - rec.t0
    rec.close()
    job.close()
    return {"speed": 8.0, "sim_s": round(sim_s, 2), "outcome": f"{sum(log)} of {len(log)} transfers placed and seated"}


def clip_case(cell, out, label, case_name):
    case = next(c for c in t7.FAULT_CASES if c[0] == case_name)
    holder = {}
    real_new_job = t7.new_job

    def new_job(*a, **k):                       # attach the recorder to the job run_case creates
        job = real_new_job(*a, **k)
        holder["rec"] = Recorder(cell, job, out / f"_frames_{label}", 2.0)
        holder["job"] = job
        return job
    t7.new_job = new_job
    try:
        res = t7.run_case(cell, case, True)
    finally:
        t7.new_job = real_new_job
    rec = holder["rec"]
    rec.close()
    return {"speed": 2.0, "sim_s": round(holder["job"].d.time - rec.t0, 2), "case": case_name,
            "outcome": res["outcome"], "as_expected": res["as_expected"], "actions": res["actions"]}


def main():
    args = sys.argv[1:]
    quick = "--quick" in args
    args = [a for a in args if a != "--quick"]
    if len(args) != 1:
        sys.exit("usage: t010_render_video.py <run directory> [--quick]")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    if not Path(BLENDER).exists():
        sys.exit(f"Blender not found at {BLENDER}")
    cell = GravCell(out)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    clips = [("hero", lambda: clip_clean(cell, out, quick))]
    cases = [("spare_slot", "blocked_15"), ("slip_regrasp", "slip_lift_50"), ("shifted_rack", "shifted_dst_15")]
    for label, name in (cases[:1] if quick else cases):
        clips.append((label, lambda label=label, name=name: clip_case(cell, out, label, name)))
    manifest = {"camera": CAMERA, "size": SIZE, "fps": FPS, "evidence": "rendered media from a simulation run",
                "renderer": f"MuJoCo {mujoco.__version__} offscreen; encoded H.264 by Blender", "clips": {}}
    for label, fn in clips:
        started = time.perf_counter()
        try:
            info = fn()
            mp4, poster = out / f"{label}.mp4", out / f"{label}_poster.jpg"
            info["frames"] = encode(out / f"_frames_{label}", mp4, poster)
            info["video_s"] = round(info["frames"] / FPS, 1)
            info.update({"file": mp4.name, "bytes": mp4.stat().st_size, "sha256": sha(mp4),
                         "poster": poster.name, "poster_sha256": sha(poster), "ok": True})
        except Exception as exc:  # recorded, not raised
            info = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        info["wall_s"] = round(time.perf_counter() - started, 1)
        manifest["clips"][label] = info
        print(f"[{'ok' if info['ok'] else 'FAIL'}] {label}: {info.get('outcome', info.get('error'))}; "
              f"{info.get('video_s', '?')} s of video, {info.get('bytes', 0) / 1e6:.1f} MB, wall {info['wall_s']} s",
              flush=True)
    (out / "render_manifest.json").write_text(json.dumps(manifest, indent=2))
    ok = sum(c["ok"] for c in manifest["clips"].values())
    print(f"\n{ok}/{len(manifest['clips'])} clips rendered")


if __name__ == "__main__":
    main()
