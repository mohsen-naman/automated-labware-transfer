"""T009 dataset: main-camera crops and gripper feedback while a tube should be held, with truth labels.

Usage:
  .venv/bin/python tools/t009_dataset.py <out dir> --seed-base N [--clean-jobs N] [--clean-per-job K]
      [--per-fault N] [--index-from I] [--modes sup,unsup] [--rate-hz 50] [--examples N] [--agent1 checkpoint.pt]
      [--low-route]

Development data only (D36): never a registered seed base (T008-T013 use 20261207-20261211, T013b 20261212;
the unsupervised mode uses seed base + 1, so neither may be one of them).
--low-route: carry on the T013b low route (sets controller/transfer.py LOW_ROUTE = True); an error if this
checkout's transfer.py has no LOW_ROUTE (T013b not merged).

Episodes are the T008 study's jobs (tools/t008_study.py), run with its randomised conditions (tube play, rack
offsets, fill mass, tube friction) and its fault injection, in two modes:
  sup     supervisor on, with the T013 slip rescue (carry low, then re-seat): the states the runtime will see;
  unsup   supervisor off (T012 mode): checks run but never act, so the arm carries on after a tube is lost or
          was never grasped, which gives "not holding" frames in every phase of the carry.
Kinds: clean (a job of --clean-per-job transfers), slip_lift, slip_carry, and (unsup only) missing: the hand
closes on nothing and carries out the whole transfer empty.

Recording: every 1/rate_hz seconds while the controller believes it carries a tube (from the grasp until the
fingers open: lift, carry, approach, lower, and the T013 settle, carry-low and re-seat phases).
Each frame stores exactly what supervisor/agent1.py computes at runtime from the main camera image, the joint
encoders and the gripper's effort and command (crop + features), plus, separately, the truth label.
--agent1: also run the runtime wrapper (supervisor/agent1.py Agent1) on every frame, from the raw camera images
and gripper signals, and store its probability as p_runtime (a check that runtime and training inputs agree).

Truth (labels and scoring only, never an input; class Truth below): a tube is held when it has touched both the
left and the right finger within the last TOUCH_WINDOW_S and the pinch lies within its cap radius + 2 mm of its
axis (between the pads). A tube in free fall between the pads is "not held".
"""
import json
import math
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import cell_config as cfg  # noqa: E402

cfg.MAIN_CAMERA_ENABLED = True       # before any cell is built: adds the main camera (no physical change)

import agent1  # noqa: E402
import t007_recovery_check as t7  # noqa: E402
import t008_study as t8  # noqa: E402
import transfer as tr  # noqa: E402
from planner import Planner  # noqa: E402
from t002_cell_check import check_gripper_calibration  # noqa: E402
from t003_grasp_check import GravCell, PLAN_MARGIN, measure_open_grip  # noqa: E402

REGISTERED = set(t8.STUDIES.values()) | {20261207, 20261212}   # 20261212: T013b (registered)
EXCLUDE_PHASES = {"open", "open_wide", "retract", "close"}
TOUCH_WINDOW_S = 0.02
RADIAL_MARGIN_M = 0.002
PHASES = ("lift", "place_transit", "place_approach", "lower", "settle", "carry_low_wait", "other", "transit")
# "transit": the park after a lost tube, with the fingers still closed (the controller has not opened them).
KINDS_BY_MODE = {"sup": ("clean", "slip_lift", "slip_carry"), "unsup": ("clean", "slip_lift", "slip_carry", "missing")}


class Truth:
    """Simulator truth for labels (scoring side). Reads tube poses and contacts; never feeds an input.

    A tube is held when it has touched the left finger (any left_* gripper geom) and the right finger within
    the last TOUCH_WINDOW_S, and the pinch point lies within its cap radius + RADIAL_MARGIN_M of its axis
    (so it is between the pads, not pressed against the outside of one finger)."""

    def __init__(self, cell):
        m = cell.model
        self.cell, self.m = cell, m
        self.tubes = {}
        for name, b in cell.tube_body.items():
            rt = cfg.RACKS[name[len("tube_"):].rsplit("_", 2)[0]][0]
            self.tubes[b] = (name, rt.tube)
        side = np.zeros(m.ngeom, int)               # 1 left finger, 2 right finger, 3 rest of the gripper
        for g in range(m.ngeom):
            n = m.body(m.geom_bodyid[g]).name
            if n.startswith("gripper/"):
                side[g] = 1 if n.startswith("gripper/left_") else 2 if n.startswith("gripper/right_") else 3
        self.side = side
        self.geom_body = m.geom_bodyid.copy()
        self.last_touch = {}                         # (tube body, side) -> time

    def step(self, d):
        n = d.ncon
        if n == 0:
            return
        g1, g2 = d.contact.geom1[:n], d.contact.geom2[:n]
        for a, b in ((g1, g2), (g2, g1)):
            hit = (self.side[a] > 0) & (self.side[b] == 0)
            for sa, body in zip(self.side[a[hit]].tolist(), self.geom_body[b[hit]].tolist()):
                if body in self.tubes:
                    self.last_touch[(body, sa)] = d.time

    def held(self, d):
        """(label, details): label 1 when some tube is held between the pads."""
        pinch = d.site_xpos[self.cell.pinch]
        best = None
        for b, (name, tube) in self.tubes.items():
            left = d.time - self.last_touch.get((b, 1), -1.0) <= TOUCH_WINDOW_S
            right = d.time - self.last_touch.get((b, 2), -1.0) <= TOUCH_WINDOW_S
            if not (left or right):
                continue
            o, z = d.xpos[b], d.xmat[b].reshape(3, 3)[:, 2]
            r = pinch - o
            s = float(r @ z)
            rho = float(np.linalg.norm(r - s * z))
            ok = left and right and rho < tube.cap_od / 2 + RADIAL_MARGIN_M
            if best is None or ok:
                best = (name, s, rho, ok, b)
            if ok:
                break
        if best is None:
            return 0, {"tube": None, "axial_m": np.nan, "radial_m": np.nan, "tilt_deg": np.nan}
        name, s, rho, ok, b = best
        tilt = math.degrees(math.acos(min(1.0, abs(float(d.xmat[b].reshape(3, 3)[2, 2])))))
        return int(ok), {"tube": name, "axial_m": s, "radial_m": rho, "tilt_deg": tilt}


class Recorder:
    """Hooks a job's step function and records frames at a fixed rate while a tube should be held."""

    def __init__(self, cell, job, cam, calib, rate_hz, keep_frames=False, agent=None):
        self.agent = agent
        self.cell, self.job, self.cam, self.calib = cell, job, cam, calib
        self.keep_frames = keep_frames    # keep some half-size full frames for example images
        self.kept_not_held = 0
        self.kin = agent1.Kinematics(cell.model, cell.ik.qadr, cell.planner.grip_qadr, cell.pinch, cell.pads)
        self.truth = Truth(cell)
        self.period = 1.0 / rate_hz
        self.rows, self.imgs, self.examples = [], [], []
        self.seg, self.was, self.next_t, self.prev = -1, False, 0.0, None
        self.target_by_body = {b: n for n, b in cell.tube_body.items()}
        step = job.ex.step

        def hooked(n=1):
            for _ in range(n):
                step(1)
                self.after_step()
        job.ex.step = hooked

    def after_step(self):
        job, d = self.job, self.job.d
        active = bool(job.watch.carrying) and job.watch.phase not in EXCLUDE_PHASES
        if active:
            self.truth.step(d)
            if not self.was:                       # a new carry segment: the runtime wrapper's reset()
                self.seg += 1
                self.prev = None
                if self.agent is not None:
                    self.agent.reset()
                self.next_t = d.time
            if d.time >= self.next_t - 1e-9:
                self.next_t += self.period
                self.sample()
        self.was = active

    def sample(self):
        c, d = self.cell, self.job.d
        # --- runtime inputs: camera image, joint encoders, gripper effort and command -------------------
        rgb, depth = self.cam.capture(d)
        arm_q = d.qpos[c.ik.qadr].copy()
        grip_q = d.qpos[c.planner.grip_qadr].copy()
        effort = float(d.actuator_force[c.grip_act])
        command = float(d.ctrl[c.grip_act])
        pinch, gap = self.kin.state(arm_q, grip_q)
        dgap = 0.0 if self.prev is None else (gap - self.prev[1]) / (d.time - self.prev[0])
        self.prev = (d.time, gap)
        img, box = agent1.crop(rgb, depth, self.calib, pinch)
        feat = agent1.features(gap, dgap, effort, command)
        p_rt = np.nan if self.agent is None else \
            self.agent.holding_probability(rgb, depth, arm_q, grip_q, effort, command, d.time)[0]
        # --- truth: label only -------------------------------------------------------------------------
        label, info = self.truth.held(d)
        target = self.target_by_body.get(self.job.watch.target)
        phase = self.job.watch.phase if self.job.watch.phase in PHASES else "other"
        self.imgs.append(agent1.quantise(img))
        self.rows.append({"t": d.time, "seg": self.seg, "phase": PHASES.index(phase), "feat": feat, "gap": gap,
                          "dgap": dgap, "effort": effort, "command": command, "label": label,
                          "target": target or "", "held_tube": info["tube"] or "", "axial": info["axial_m"],
                          "radial": info["radial_m"], "tilt": info["tilt_deg"],
                          "hold_check_on": self.job.ex.hold_cap is not None, "p_runtime": p_rt})
        k = len(self.rows) - 1
        keep = self.keep_frames and (k % 10 == 0 or (label == 0 and self.kept_not_held < 20))
        self.kept_not_held += int(keep and label == 0)
        self.examples.append((k, rgb[::2, ::2].copy() if keep else None, (box[0] / 2, box[1] / 2, box[2] / 2)))

    def arrays(self):
        r = self.rows
        if not r:
            return None
        return {"rgb": np.stack([x[0] for x in self.imgs]), "depth": np.stack([x[1] for x in self.imgs]), "feat": np.stack([x["feat"] for x in r]).astype(np.float32),
                "label": np.array([x["label"] for x in r], np.uint8),
                "t": np.array([x["t"] for x in r]), "seg": np.array([x["seg"] for x in r], np.int16),
                "phase": np.array([x["phase"] for x in r], np.int8), "gap": np.array([x["gap"] for x in r]),
                "dgap": np.array([x["dgap"] for x in r]), "effort": np.array([x["effort"] for x in r]),
                "command": np.array([x["command"] for x in r]),
                "target": np.array([x["target"] for x in r]), "held_tube": np.array([x["held_tube"] for x in r]),
                "axial": np.array([x["axial"] for x in r]), "radial": np.array([x["radial"] for x in r]),
                "tilt": np.array([x["tilt"] for x in r]),
                "hold_check_on": np.array([x["hold_check_on"] for x in r], bool),
                "p_runtime": np.array([x["p_runtime"] for x in r], np.float32)}


def save_examples(rec, out, tag, n):
    """A few crops as the network sees them (RGB and depth, enlarged) next to the full frame with the crop box."""
    from PIL import Image, ImageDraw
    if n <= 0 or not rec.rows:
        return []
    labels = np.array([x["label"] for x in rec.rows])
    picks = []
    for want in (1, 0):                       # held and not-held frames, spread over the episode
        idx = [i for i, (k, rgb, _) in enumerate(rec.examples) if labels[k] == want and rgb is not None]
        if idx:
            picks += [idx[int(j)] for j in np.linspace(0, len(idx) - 1, min(n, len(idx)))]
    paths = []
    for i in sorted(set(picks)):
        k, rgb, (u, v, half) = rec.examples[i]
        x = agent1.dequantise(*rec.imgs[k])
        col = Image.fromarray((x[:3].transpose(1, 2, 0) * 255).clip(0, 255).astype(np.uint8)).resize((256, 256),
                                                                                                    Image.NEAREST)
        dep = Image.fromarray(((x[3] + 1) * 127.5).clip(0, 255).astype(np.uint8)).resize((256, 256), Image.NEAREST)
        full = Image.fromarray(rgb)
        dr = ImageDraw.Draw(full)
        dr.rectangle([u - half, v - half, u + half, v + half], outline=(0, 200, 0), width=3)
        full = full.resize((455, 256))   # kept frames are half size (640 x 360)
        canvas = Image.new("RGB", (256 * 2 + 455, 256 + 22), (255, 255, 255))
        canvas.paste(col, (0, 0))
        canvas.paste(dep.convert("RGB"), (256, 0))
        canvas.paste(full, (512, 0))
        r = rec.rows[k]
        ImageDraw.Draw(canvas).text((4, 260), f"{tag} t={r['t']:.2f}s phase={PHASES[r['phase']]} gap={r['gap']:.1f}mm "
                                              f"effort={r['effort']:.2f} truth={'HELD' if r['label'] else 'NOT HELD'}",
                                    fill=(0, 0, 0))
        p = out / f"{tag}_f{k:04d}_{'held' if r['label'] else 'not_held'}.png"
        canvas.save(p)
        paths.append(str(p))
    return paths


def run_episode(cell, cam, calib, mode, kind, seed_base, index, args, out):
    holder = {}
    orig = t8.new_job

    def new_job_rec(c, cond, extra_shift=None):
        job = orig(c, cond, extra_shift)
        holder["rec"] = Recorder(c, job, cam, calib, args["rate_hz"], args["examples"] > 0, args.get("agent"))
        holder["cond"] = cond
        return job
    t8.new_job = new_job_rec
    t8.SUPERVISED = mode == "sup"
    t7.CARRY_LOW = mode == "sup"
    t8.SETTLE_TO_REST = True
    t8.CLEAN_PER_JOB = args["clean_per_job"]
    sb = seed_base if mode == "sup" else seed_base + 1
    tag = f"{mode}_{kind}_{index:04d}"
    t0 = time.perf_counter()
    meta = {"episode": tag, "mode": mode, "kind": kind, "index": index, "seed_base": sb}
    try:
        row = t8.run_clean_job(cell, sb, index) if kind == "clean" else t8.run_fault_case(cell, sb, kind, index)
        meta["result"] = {k: row.get(k) for k in ("class", "outcome", "params", "source", "fault_triggered", "picks")
                          if k in row}
        if kind == "clean":
            meta["result"]["classes"] = [t.get("class") for t in row.get("transfers", [])]
    except Exception as exc:  # noqa: BLE001  recorded, the dataset goes on
        meta["error"] = f"{type(exc).__name__}: {exc}"
        meta["trace"] = traceback.format_exc()[-1200:]
    finally:
        t8.new_job = orig
    rec = holder.get("rec")
    if rec is not None:
        cond = holder["cond"]
        meta["conditions"] = cond.record()
        meta["mass_fill"] = {n: cond.fill[n] for n in sorted(set(x["target"] for x in rec.rows if x["target"]))}
        meta["hold_events"] = [e for e in rec.job.sup.events if e["gate"] == "hold"]
        arr = rec.arrays()
        meta["frames"] = 0 if arr is None else int(len(arr["label"]))
        meta["held_frames"] = 0 if arr is None else int(arr["label"].sum())
        if arr is not None:
            np.savez_compressed(out / "episodes" / f"{tag}.npz", **arr)
        meta["examples"] = save_examples(rec, out / "examples", tag, args["examples"])
    meta["wall_s"] = round(time.perf_counter() - t0, 1)
    return meta


def visual_fills(cell):
    return {t["name"]: t["fill"] for t in cell.info["tubes"]}


def main():
    a = sys.argv[1:]

    def opt(name, default, cast=int):
        if name in a:
            k = a.index(name)
            v = cast(a[k + 1])
            del a[k:k + 2]
            return v
        return default
    seed_base = opt("--seed-base", None)
    args = {"clean_jobs": opt("--clean-jobs", 2), "clean_per_job": opt("--clean-per-job", 3),
            "per_fault": opt("--per-fault", 2), "index_from": opt("--index-from", 0),
            "modes": opt("--modes", "sup,unsup", str).split(","), "rate_hz": opt("--rate-hz", 50.0, float),
            "examples": opt("--examples", 0), "agent1": opt("--agent1", None, str), "low_route": "--low-route" in a}
    if args["low_route"]:
        a.remove("--low-route")
        if not hasattr(tr, "LOW_ROUTE"):
            sys.exit("--low-route: controller/transfer.py has no LOW_ROUTE in this checkout (T013b is not merged here)")
        tr.LOW_ROUTE = True
    if len(a) != 1 or seed_base is None:
        sys.exit(__doc__)
    if seed_base in REGISTERED or seed_base + 1 in REGISTERED:
        sys.exit(f"seed base {seed_base} (or +1) is a registered study seed base: development data must not use it")
    out = Path(a[0]).resolve()
    (out / "episodes").mkdir(parents=True, exist_ok=True)
    (out / "examples").mkdir(exist_ok=True)
    cell = GravCell(out)
    cell.planner = Planner(cell.model, cfg.PINCH_SITE, cfg.ARM_JOINTS, PLAN_MARGIN)
    cell.nominal_body_pos = cell.model.body_pos.copy()
    check_gripper_calibration(cell)
    measure_open_grip(cell)
    name, _, _, _, size = cfg.MAIN_CAMERA
    cam = agent1.MainCamera(cell.model, name, size)
    calib = agent1.Calibration(cell.model, name, size)
    if args["agent1"]:
        args["agent"] = agent1.Agent1(args["agent1"], cell.model, cell.ik.qadr, cell.planner.grip_qadr, cell.pinch,
                                      cell.pads, name, size)
    setup = {"seed_base": seed_base, **{k: v for k, v in args.items() if k != "agent"}, "main_camera": cfg.MAIN_CAMERA, "crop_m": agent1.CROP_M,
             "crop_px": agent1.CROP_PX, "crop_below_pinch_m": agent1.CROP_BELOW_PINCH_M, "phases": PHASES,
             "visual_fill": visual_fills(cell), "touch_window_s": TOUCH_WINDOW_S, "radial_margin_m": RADIAL_MARGIN_M,
             "registered_seed_bases_refused": sorted(REGISTERED)}
    (out / f"setup_{args['index_from']}.json").write_text(json.dumps(setup, indent=1, default=str))
    jobs = []
    lo = args["index_from"]
    for i in range(lo, lo + max(args["clean_jobs"], args["per_fault"])):
        for mode in args["modes"]:
            for kind in KINDS_BY_MODE[mode]:
                n = args["clean_jobs"] if kind == "clean" else args["per_fault"]
                if i < lo + n:
                    jobs.append((mode, kind, i))
    started = time.perf_counter()
    with open(out / f"index_{lo}.jsonl", "w") as fh:
        for k, (mode, kind, i) in enumerate(jobs, 1):
            meta = run_episode(cell, cam, calib, mode, kind, seed_base, i, args, out)
            fh.write(json.dumps(meta, default=float) + "\n")
            fh.flush()
            print(f"[{k}/{len(jobs)}] {meta['episode']}: {meta.get('frames', 0)} frames "
                  f"({meta.get('held_frames', 0)} held), {meta.get('error') or meta.get('result', {}).get('class') or meta.get('result', {}).get('classes') or ''} "
                  f"({meta['wall_s']} s, total {(time.perf_counter() - started) / 60:.1f} min)", flush=True)
    cam.close()


if __name__ == "__main__":
    main()
