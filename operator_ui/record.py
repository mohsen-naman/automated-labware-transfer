"""Labware Transfer recordings (T035 step 6, D76): one normal job per tube size, recorded for the static replay of the
operator interface on the article page (operator_ui/replay/).

  .venv/bin/python operator_ui/record.py <out dir> --seed-base N [--official] [--sizes 15,50] [--fps 10]

Two processes may record into the same out dir at once, one size each (--sizes 15 and --sizes 50); a size already
recorded there is refused.

Each job runs on the simulated cell through the job runner, as the server runs it, with no operator but the Start
press: 15 mL all 24 tubes, 50 mL all 12 tubes, one load. Normal jobs only: a job with any message (a stop, a notice,
even an info), a check that finds something to fix, or a tube not moved, is not a recording; the tool stops with the
reason and keeps what it wrote. Per job, a folder <out>/<size>/ with:

  live.mp4       the live view (MuJoCo's offscreen renderer, the server's fixed camera, 640 x 400), one frame every
                 1/fps s of simulated time from the Start press to the end of the job, H.264 (macOS AVFoundation,
                 operator_ui/encode_h264.swift, compiled with swiftc into a scratch folder: nothing installed)
  timeline.json  every status the server would have sent, sampled at every frame, stamped with the simulated time
                 since the Start press (t, s) and the frame number; each entry holds only the fields that changed;
                 and the tube boundaries (bounds: the time before each tube and the full status there, where the
                 real Pause takes effect)
  check.json     the status at the check before start (the check's result and the Start question)
  report.json, report.html, <job>.csv   the job's report (operator_ui/report.py, unchanged formats)
  verify.json    the robot's record of the job against the tube system's own loop on the same seed, without the
                 runner and without rendering (the recording changes nothing the robot does)
  manifest.json  the run record (command, commit, dirty tree, seed base), the job, and SHA-256 and size of every file

Seeds: job k of the run uses (seed base, k, 0): 15 mL k = 1, 50 mL k = 2, as tools/t035_check.py's S1 and S2. A
registered study's seed base is refused; with --official the development base is refused too (tools/t035_common.py).
The job clock starts at a fixed wall time (--start), so a recording is the same on every machine.
"""
import datetime as dt
import hashlib
import io
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(HERE), str(ROOT / "tools")]

import runner as rn  # noqa: E402
import report as rp  # noqa: E402
import server as sv  # noqa: E402
import t035_common as tc  # noqa: E402

SIZES = {15: ("r15_src", "r15_dst", 1), 50: ("r50_src", "r50_dst", 2)}     # size -> racks, seed index
FRAME_SIZE = sv.FRAME_SIZE                    # 640 x 400, as the server's live view
BIT_RATE = 250_000                            # bit/s: about 4.5 MB for a 15 mL job of about 140 s
VIDEO_LIMIT_MB = 6.0
START = "2026-12-10T10:00:00"                 # the recorded job clock's wall time at the job's start
ENCODER = HERE / "encode_h264.swift"


class NotNormal(RuntimeError):
    pass


class Visitor(rn.Operator):
    """The only answer of a normal job: Start after the check. Anything else means the job is not normal."""

    def __init__(self, rec):
        self.rec = rec

    def ready(self, runner, check):
        self.rec.at_start(runner, check)
        return "start"

    def before_tube(self, runner, line):        # a tube boundary: where a Pause would take effect
        self.rec.boundary(runner, line)
        return None

    def precheck(self, runner, msg):
        raise NotNormal(f"the check found something to fix: {msg.get('code')}")

    def stop(self, runner, msg):
        raise NotNormal(f"a stop: {msg.get('code')}")

    def remove_tube(self, runner, msg):
        raise NotNormal(f"a held tube: {msg.get('code')}")

    def area_clear(self, runner, msg):
        raise NotNormal("Area clear? was asked")

    def notice(self, runner, msg):
        raise NotNormal(f"a notice: {msg.get('code')}")

    def swap(self, runner, msg):
        raise NotNormal("a rack swap")


def encoder_binary(scratch):
    """Compile the Swift encoder once per source version (scratch folder, not the repository)."""
    src = ENCODER.read_bytes()
    exe = Path(scratch) / f"encode_h264-{hashlib.sha256(src).hexdigest()[:12]}"
    if not exe.exists():
        Path(scratch).mkdir(parents=True, exist_ok=True)
        r = subprocess.run(["swiftc", "-O", "-o", str(exe), str(ENCODER)], capture_output=True, text=True)
        if r.returncode != 0:
            sys.exit(f"swiftc could not build the encoder: {r.stderr[-800:]}")
    return exe


def diff(prev, cur):
    """The top-level fields of cur that differ from prev."""
    return {k: v for k, v in cur.items() if prev.get(k, object()) != v} | (
        {"_drop": sorted(k for k in prev if k not in cur)} if any(k not in cur for k in prev) else {})


class Recorder:
    """Renders the live view and samples the status at fixed simulated-time steps (cell thread, as the server)."""

    def __init__(self, model, fps, video, exe):
        import mujoco
        self.mujoco, self.fps = mujoco, fps
        self.renderer = mujoco.Renderer(model, height=FRAME_SIZE[1], width=FRAME_SIZE[0])
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth, cam.elevation, cam.distance = sv.VIEW["azimuth"], sv.VIEW["elevation"], sv.VIEW["distance"]
        cam.lookat[:] = sv.VIEW["lookat"]
        self.cam = cam
        self.enc = subprocess.Popen([str(exe), str(video), str(FRAME_SIZE[0]), str(FRAME_SIZE[1]), str(fps),
                                     str(BIT_RATE)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE)
        self.started, self.n, self.t0 = False, 0, None
        self.entries, self.last, self.bounds = [], {}, []
        self.check_status = None

    def status(self, r, **kw):
        return json.loads(json.dumps({"phase": "job", "question": None, **sv.snapshot(r), **kw}, default=str))

    def attach(self, r):
        job = r.job
        orig = job.ex.step

        def step(*a, **k):
            out = orig(*a, **k)
            if self.started:
                self.tick(r)
            return out
        job.ex.step = step

    def at_start(self, r, check):
        self.check_status = self.status(r, question={"id": 1, "kind": "ready", "message": None,
                                                     "buttons": ["start", "back"], "check": check})
        self.started, self.t0 = True, float(r.job.d.time)
        self.tick(r)

    def boundary(self, r, line):
        """The status between two tubes, as the screen would show it if the job paused here."""
        if self.started:
            self.bounds.append({"t": round(float(r.job.d.time) - self.t0, 4), "line": line, "status": self.status(r)})

    def tick(self, r, final=False):
        t = float(r.job.d.time) - self.t0
        while final or t + 1e-9 >= self.n / self.fps:
            self.renderer.update_scene(r.job.d, camera=self.cam)
            self.enc.stdin.write(self.renderer.render().tobytes())
            st = self.status(r)
            ch = diff(self.last, st)
            if ch or not self.entries:
                self.entries.append({"t": round(self.n / self.fps, 3), "frame": self.n, "set": ch})
            self.last = st
            self.n += 1
            final = False

    def finish(self, r, rep):
        self.tick(r, final=True)                       # the last frame, as the job ends
        end = self.status(r, phase="report", state="done")
        self.entries.append({"t": round(self.n / self.fps, 3), "frame": self.n, "set": diff(self.last, end)})
        self.enc.stdin.close()
        self.enc.wait()
        out, err = self.enc.stdout.read(), self.enc.stderr.read()
        if self.enc.returncode != 0:
            raise RuntimeError(f"the encoder failed: {err.decode()[-500:]}")
        return out.decode().strip()


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def record_job(size, base, out, fps, start, exe, run_record):
    import numpy as np
    src, dst, k = SIZES[size]
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    w0 = time.perf_counter()
    rn.configure()
    cell = rn.build_cell(Path(tempfile.mkdtemp(prefix="t035rec")))
    order = {"format": "tube-transfer-job/1", "job_id": f"J-DEMO-{size}", "created": start,
             "tube_size_ml": size, "from_rack": src, "to_rack": dst, "tubes": "all", "slot_map": "same",
             "order": "rows", "loads": 1, "operator": "Demo"}
    seed = [base, k, 0]
    cond = rn.t8.Conditions(cell, np.random.default_rng(seed))
    rec = Recorder(cell.model, fps, out / "live.mp4", exe)
    r = rn.Runner(cell, order, Visitor(rec), cond, start_time=dt.datetime.fromisoformat(start),
                  wait_clock=lambda: 0.0)
    job = r.prepare()
    rec.attach(r)
    scoring = []
    real = rn.t7.transfer

    def recorded(*a, **kw):                    # the robot's record, for verify.json only
        res, q = real(*a, **kw)
        scoring.append(res)
        return res, q
    rn.t7.transfer = recorded
    try:
        rep = r.run()
    finally:
        rn.t7.transfer = real
    enc = rec.finish(r, rep)
    import t035_check as tk
    mine = tk.placements(scoring, cell, job.d)
    job.close()
    cond.restore()
    problems = []
    s = rep["summary"]
    if rep["messages"] or rep["end"] != "done" or s["moved"] != s["planned"]:
        problems.append(f"not a normal job: end {rep['end']}, moved {s['moved']} of {s['planned']}, "
                        f"messages {[m['code'] for m in rep['messages']]}")
    files = rp.write_all(rep, out)
    (out / "check.json").write_text(json.dumps(rec.check_status, indent=1))
    timeline = {"format": "tube-transfer-timeline/1", "job_id": order["job_id"], "fps": fps,
                "frames": rec.n, "duration_s": round(rec.n / fps, 3), "frame_size": list(FRAME_SIZE),
                "entries": rec.entries, "bounds": rec.bounds}
    (out / "timeline.json").write_text(json.dumps(timeline, separators=(",", ":")))
    # the same job by the tube system's own loop, no runner, no rendering
    cond2 = rn.t8.Conditions(cell, np.random.default_rng(seed))
    ref = tk.direct(cell, order, cond2)
    d = tk.regression(mine, ref)
    (out / "verify.json").write_text(json.dumps({"same_as_direct": not d, "differences": d[:20],
                                                 "transfers": len(mine["transfers"])}, indent=1))
    if d:
        problems.append(f"the recorded job differs from the tube system's own loop: {d[:3]}")
    mb = (out / "live.mp4").stat().st_size / 1e6
    if mb > VIDEO_LIMIT_MB:
        problems.append(f"live.mp4 is {mb:.1f} MB, over {VIDEO_LIMIT_MB} MB")
    names = ["live.mp4", "timeline.json", "check.json", "report.json", "report.html", files["csv"].name,
             "verify.json"]
    manifest = {"format": "tube-transfer-recording/1", "run": run_record, "size_ml": size, "job": order,
                "seed": seed, "fps": fps, "frames": rec.n, "duration_s": round(rec.n / fps, 3), "encoder": enc,
                "summary": s, "normal": not problems, "problems": problems,
                "wall_s_indicative": round(time.perf_counter() - w0, 1),
                "files": {n: {"bytes": (out / n).stat().st_size, "sha256": sha256(out / n)} for n in names}}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    return manifest


def main():
    args = sys.argv[1:]
    base = tc.take_option(args, "--seed-base", int, None)
    official = tc.take_flag(args, "--official")
    sizes = [int(x) for x in tc.take_option(args, "--sizes", str, "15,50").split(",")]
    fps = tc.take_option(args, "--fps", int, 10)
    start = tc.take_option(args, "--start", str, START)
    if base is None or len(args) != 1:
        sys.exit(__doc__)
    tc.check_seed_base(base, official)
    out = Path(args[0]).resolve()
    taken = [str(z) for z in sizes if (out / str(z)).exists()]
    if taken:
        sys.exit(f"{out} already holds a recording for {', '.join(taken)} mL: use a new directory")
    out.mkdir(parents=True, exist_ok=True)
    run_record = tc.run_record(base, official)
    exe = encoder_binary(Path(tempfile.gettempdir()) / "t035_encoder")
    ok = True
    for size in sizes:
        m = record_job(size, base, out / str(size), fps, start, exe, run_record)
        ok &= m["normal"]
        print(f"{size} mL: normal {m['normal']} frames {m['frames']} ({m['duration_s']} s) "
              f"video {m['files']['live.mp4']['bytes'] / 1e6:.2f} MB moved {m['summary']['moved']} of "
              f"{m['summary']['planned']} {m['problems'] or ''} ({m['wall_s_indicative']} s)", flush=True)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
