"""T040 render (D87, D88): realistic videos of media bottles and cryovials, from replayed item-cell runs, in the look
of the tube videos (D49, D50, D51, T020, T027).

Usage:
  .venv/bin/python tools/t040_render.py <output directory> (--runs ITEM=DIR,... | --fault-runs ITEM=DIR,...)
        [--clips a,b,...] [--check-only] [--posters] [--quick] [--size WxH] [--samples N] [--keep-frames] [--list]
        [--job ITEM=J,...] [--transfer ITEM=K,...] [--case ITEM_KIND=C,...] [--job-cam hero|near]
  --runs       the clean run directory of each item type (written by tools/t034_check.py: setup.json, jobs.jsonl),
               e.g. bottle100=benchmark/runs/<...>-T039b-clean/clean_bottle100
  --fault-runs the fault run directory of each item type (tools/t034_faults.py: setup.json, cases.jsonl)
               Clean and problem clips replay different runs: render them in separate invocations.
  --clips      clip names (default: the page's clips, PAGE_CLIPS, of the items given); --list prints the table
  --job        the clean job a clip shows (job clips: default the first job with every transfer placed and no re-seat
               or recovery; single-transfer clips: default
               the first job whose first transfer moved an item filled half or more)
  --transfer   single-transfer clips: the transfer in the job
  --case       problem clips: the fault case, e.g. cryo2_blocked=1 (default: the first case of the kind with the
               expected outcome; recorded in the manifest)
  --job-cam    job clips, overriding JOB_CAM (bottles_job: "hero", the owner's full view; cryo2_job: "inset", the
               full view with a close-up inset at the top right following the gripper, as the tube clips' inset;
               reviewer, step 2). "near" (development only): the hero camera's direction, closer.
               The cryovial's problem clips carry the same inset (INSET_ITEMS).
  --check-only replay every job or case the clips need and compare it with its record (replay_check.json)
  --stills     development, with --posters: frame numbers of the video to render as stills
  --posters    development: render only the poster frames, at the full size; no video (job clips: frame 0 and the
               frame 0.5 s after each job's second carry starts)
  --quick      development: 640 x 360 and 8 samples
  --keep-frames development: keep the JPEG frames after encoding

Clips (the page shows the chosen item type's clips; PAGE_CLIPS):
  bottles_job   the top card's media bottle clip, as the tube top video (T021): one whole 100 mL job, then one whole
                250 mL job, full view (the tube clips' hero camera, T027), 2x, each job ending on a 1.5 s hold
                "N / N placed · worst x mm" from the record.
  cryo2_job     the top card's cryovial clip: one whole cryovial job, the same way.
  <item>_missing, <item>_blocked, <item>_moved
                the problem clips, full view: a missing item (the empty slot is skipped), the destination taken (the
                item is returned to its own slot and the operator notified), the holder moved (found again, the job
                finishes); the tube problem clips' overlay and rings (t014).
  <item>_full, <item>_close
                one clean transfer, full view (real time) or close-up (the grasp and the place at 0.5x). Not on the
                page now; kept available.

Evidence type: rendered media from replayed simulation runs (D24, D49). Development renders are not evidence; the
article's videos come from a Coordinator render run of a reviewed official run (D36, D87).

Steps per clip:
  1. Replay (tools/t040_record.py): the job is re-simulated with the run tool's own code and compared with its
     record; a job that does not match is not rendered ("unusable").
  2. The frame plan: simulated times of the output frames at the clip's speeds; the recorded state nearest before
     each (SNAP_DT = 1/120 s).
  3. Checks on the shown states (rendering checks): every holder and the robot inside the full view's image
     (t014's view_check), and no item lying or fallen: every shown item within UPRIGHT_DEG of the vertical.
  4. Blender (tools/t040_item_scene.py, one process): every body's world pose per output frame (MuJoCo forward
     kinematics of the replayed state, t014's export_poses) is keyframed and rendered with EEVEE.
  5. The overlay (t014's Hud, no "\x4dAS", nothing about how the clip was made): line 1 the item and the speed, line 2
     the placed count and, after the release, the scored placement error from the record (simulator truth, scoring
     only), "Simulation" bottom right.
  6. Encode to H.264 (t014's encode: Blender's FFmpeg, BITRATE_KBPS), frames deleted; posters as PNG.
Writes render_manifest.json, replay_check.json and <clip>.json (sidecar: run, job, transfer, seed base, check).
"""
import bisect
import json
import math
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import cell_config as cfg  # noqa: E402
import labware  # noqa: E402
import t014_render_compare as R14  # noqa: E402
import t040_record as REC  # noqa: E402

FPS = R14.FPS
SIZE = R14.SIZE
FIRST_HOLD_S = 2.0          # the full view's first frame, held (the page's poster)
HOLD_END_S = R14.HOLD_END_S
LEAD_S = R14.CLEAN_LEAD_S   # a transfer starts this long before its first check (pre_pick)
SLOW = 0.5                  # the close-up's grasp and place
SLOW_PAD_S = (0.3, 0.4)     # slow motion from this long before the descent / lowering to this long after close / release
UPRIGHT_DEG = 10.0          # D75's lean limit: no item shown leaning more than this (no fallen or lying items)
SAMPLES = {"hero": 24, "closeup": 16}
BITRATE_KBPS = R14.BITRATE_KBPS
CLIP_LIMIT_MB = R14.CLIP_LIMIT_MB
ITEM_TEXT = {"bottle100": "100 mL media bottle", "bottle250": "250 mL media bottle", "cryo2": "2 mL cryovial"}
# The close-up's free camera per item: distance (m), elevation (deg), vertical field of view (deg), the aim's height
# over the item's base as a share of its height, and how far below the pinch the aim sits in the carry (m).
CLOSE = {"bottle100": {"dist": 0.72, "el": -24.0, "fovy": 26.0, "aim": 0.55, "drop": 0.05},
         "bottle250": {"dist": 0.85, "el": -24.0, "fovy": 26.0, "aim": 0.55, "drop": 0.07},
         "cryo2": {"dist": 0.50, "el": -32.0, "fovy": 24.0, "aim": 0.55, "drop": 0.025}}
FOCUS_TAU_S = R14.FOCUS_TAU_S
BLENDER_SCRIPT = "t040_item_scene.py"
ITEM_CAM_SCALE, ITEM_CAM_Z = 0.80, 0.30    # --full-cam item (development proposal)


FAULT_KINDS = ("missing", "blocked", "moved")
# The page's clips (owner, via the Main Reviewer, after step 1): the 250 mL bottle in the full view (the top card), the
# cryovial's close-up, and the three problem clips of each of these two item types. The other clips stay available.
# After that, the top card's clips became whole jobs at 2x as the tube top video (bottles_job, cryo2_job; owner).
PAGE_CLIPS = ("bottles_job", "cryo2_job", "bottle250_missing", "bottle250_blocked", "bottle250_moved",
              "cryo2_missing", "cryo2_blocked", "cryo2_moved")


def clip_table(items):
    out = {}
    for it in items:
        out[f"{it}_full"] = {"item": it, "kind": "clean", "view": "hero",
                             "why": f"one clean {ITEM_TEXT[it]} transfer, full view, real time"}
        out[f"{it}_close"] = {"item": it, "kind": "clean", "view": "closeup",
                              "why": f"one clean {ITEM_TEXT[it]} transfer, close-up of the grasp and the place"}
        for kind in FAULT_KINDS:
            out[f"{it}_{kind}"] = {"item": it, "kind": kind, "view": "hero", "why": FAULT[kind]["why"].format(
                item=ITEM_TEXT[it])}
    return out


# --- the scene for Blender -------------------------------------------------------------------------------------------
def full_camera(item, mode):
    """The full view's camera. "hero" (default, T027): the tube clips' hero camera, the whole cell. "item"
    (development proposal): the same direction and lens, moved in along its axis (ITEM_CAM_SCALE of the distance)
    and aimed at the centre of the item's two holders, so the item's holders and the robot fill more of the frame."""
    if mode == "hero":
        return dict(R14.HERO_CAM)
    src, dst = REC.T.PAIRS[item]
    c = (np.array(cfg.RACKS[src][1]) + np.array(cfg.RACKS[dst][1])) / 2
    target = np.array([c[0], c[1], ITEM_CAM_Z])
    pos = target + (np.array(R14.HERO_CAM["pos"]) - np.array(R14.HERO_CAM["target"])) * ITEM_CAM_SCALE
    return {"pos": tuple(float(x) for x in pos), "target": tuple(float(x) for x in target),
            "fovy": R14.HERO_CAM["fovy"], "fstop": R14.HERO_CAM["fstop"]}


def export_item_scene(cell, rep, folder, cam=None):
    """scene.json and meshes.npz for t040_item_scene.py: the robot's visual geoms (as t014 exports them), every item
    (type, parts, liquid floor and radius, the job's fill as a liquid height, cap colour), every holder (type, grid,
    footprint, side tab), and the cameras."""
    m = cell.model
    folder.mkdir(parents=True, exist_ok=True)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    geoms, meshes, bodies = [], {}, set()
    for g in range(m.ngeom):                 # the robot, exactly as t014's export_scene
        if m.geom_group[g] != 2:
            continue
        b, mid = int(m.geom_bodyid[g]), int(m.geom_dataid[g])
        mat = m.mat(m.geom_matid[g]).name if m.geom_matid[g] >= 0 else None
        geoms.append({"id": g, "body": b, "role": "robot", "type": int(m.geom_type[g]),
                      "size": m.geom_size[g].tolist(), "pos": m.geom_pos[g].tolist(), "quat": m.geom_quat[g].tolist(),
                      "rgba": (m.mat_rgba[m.geom_matid[g]] if mat else m.geom_rgba[g]).round(3).tolist(),
                      "material": mat, "mesh": mid if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else None})
        bodies.add(b)
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and mid not in meshes:
            va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            meshes[f"v{mid}"], meshes[f"f{mid}"] = m.mesh_vert[va:va + vn].copy(), m.mesh_face[fa:fa + fn].copy()
    items = []
    for name, b in cell.tube_body.items():
        rack, _ = R14.tube_slot(name)
        item = cfg.RACKS[rack][0].tube.item
        # the parts as the compiled model has them (cylinders on the body's axis), checked against labware
        parts = []
        for k, (z0, z1, r, kind) in enumerate(item.parts):
            gname = next(n for n in (f"{name}_p{k}", f"{name}_glass_p{k}") if mujoco.mj_name2id(
                m, mujoco.mjtObj.mjOBJ_GEOM, n) >= 0)
            g = m.geom(gname)
            assert abs(g.size[0] - r) < 1e-9 and abs(2 * g.size[1] - (z1 - z0)) < 1e-9 and \
                abs(g.pos[2] - (z0 + z1) / 2) < 1e-9, f"{gname} differs from labware"
            parts.append([z0, z1, r, kind])
        fill = rep["fills"][name]
        z0, z1, r_l = item.liquid
        fill_h = min(fill * item.volume_ml * 1e-6 / (math.pi * r_l ** 2), z1 - z0)
        items.append({"name": name, "body": int(b), "type": item.name, "parts": parts, "liquid": list(item.liquid),
                      "fill": fill, "fill_h": fill_h, "cap_rgb": list(labware.ITEM_RGBA[item.name][:3])})
        bodies.add(int(b))
    racks = []
    for name, (rt, _, _) in cfg.RACKS.items():
        b = m.body(name).id
        w, dd = rt.size_xy
        marks = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == b and m.geom(g).name.startswith(f"{name}_mark"):
                marks.append({"size": m.geom_size[g].tolist(), "pos": m.geom_pos[g].tolist(),
                              "rgba": m.geom_rgba[g].tolist()})
        racks.append({"name": name, "body": int(b), "type": rt.name, "kind": "sbs" if rt.name == "rackSBS24" else
                      "plate", "nx": rt.nx, "ny": rt.ny, "pitch": rt.pitch, "hole": rt.hole, "grid_z": rt.grid_z,
                      "grid_t": rt.grid_t, "base_t": rt.base_t, "bar": rt.bar, "w": w, "d": dd, "marks": marks})
        bodies.add(int(b))
    cid = m.camera(R14.CAMERA).id
    cam = cam or R14.HERO_CAM
    hero_mat = R14.look_mat(cam["pos"], cam["target"])
    cams = {"overview": {"pos": d.cam_xpos[cid].tolist(), "mat": d.cam_xmat[cid].reshape(3, 3).tolist(),
                         "fovy": float(m.cam_fovy[cid])},
            "closeup": {"fovy": float(m.vis.global_.fovy)},
            "hero": {"pos": list(cam["pos"]), "mat": hero_mat.tolist(), "fovy": cam["fovy"],
                     "dof": {"focus_m": float(np.linalg.norm(np.subtract(cam["pos"], cam["target"]))),
                             "fstop": cam["fstop"]}}}
    scene = {"geoms": geoms, "tubes": [], "items": items, "racks": racks, "body_ids": sorted(bodies),
             "cameras": cams, "table_half": list(cfg.TABLE_HALF), "floor_z": cfg.FLOOR_Z}
    (folder / "scene.json").write_text(json.dumps(scene))
    np.savez_compressed(folder / "meshes.npz", **meshes)
    return scene


# --- the transfer and the frame plan ---------------------------------------------------------------------------------
def transfers(rep):
    """Per transfer of the replayed clean job: (item body name, start, release, end) in simulated seconds, from the
    memory log: start its first pre_pick, release its last release, end the next transfer's pre_pick (or the
    tape's end)."""
    mem, out = rep["memory"], []
    for t in rep["row"]["transfers"]:
        recs = [r for r in mem if r.get("tube") == t["tube"]]
        start = min(r["t"] for r in recs if r["checkpoint"] == "pre_pick")
        rel = [r["t"] for r in recs if r["checkpoint"] == "release"]
        out.append([t["tube"], start, max(rel) if rel else None, None])
    for k, x in enumerate(out):
        x[3] = out[k + 1][1] if k + 1 < len(out) else rep["tape"].t[-1]
    return out


def choose_job(run, item, job=None, transfer=None):
    """(job, transfer, why) a clip shows, read from the run's record before any replay. Default: the first job (in
    the record's order) whose first transfer moved an item with a fill of 0.5 or more (the record's transfers[0].fill:
    the liquid shows) and was placed correctly, so the clip opens on a clear first frame (the arm at the look pose,
    the source holder full, the destination empty). --job / --transfer override it."""
    rows = [json.loads(x) for x in (Path(run) / "jobs.jsonl").read_text().splitlines() if x.strip()]
    rows = [r for r in rows if r.get("item") == item]
    if job is not None:
        return job, transfer or 0, "chosen by --job/--transfer"
    for r in rows:
        t = (r.get("transfers") or [{}])[0]
        if (t.get("fill") or 0) >= 0.5 and t.get("placed_ok"):
            return r["index"], 0, ("the first job whose first transfer moved an item filled half or more and placed "
                                   "it correctly")
    return rows[0]["index"], 0, "the first job (no first transfer of a filled item placed correctly)"


def phase_times(rep, a, b):
    """{phase: [first start, last end]} of the controller's phases within [a, b] (from the tape)."""
    tape, out = rep["tape"], {}
    prev = None
    for t, p in zip(tape.t, tape.phase):
        if t < a or t > b:
            continue
        if p != prev:
            out.setdefault(p, [t, t])
        out[p][1] = t
        prev = p
    return out


def speed_windows(rep, a, b, view):
    """[(t0, t1, speed)] covering [a, b]: real time; the close-up's grasp (descend to close) and place (lower to the
    release) at SLOW."""
    if view != "closeup":
        return [(a, b, 1.0)]
    ph = phase_times(rep, a, b)
    tube = rep["row"]["transfers"][rep["k"]]["tube"]
    rel = max(r["t"] for r in rep["memory"] if r.get("tube") == tube and r["checkpoint"] == "release")
    slow = []
    if "descend" in ph and "close" in ph:
        slow.append((ph["descend"][0] - SLOW_PAD_S[0], ph["close"][1] + SLOW_PAD_S[1]))
    if "lower" in ph:
        slow.append((ph["lower"][0] - SLOW_PAD_S[0], rel + SLOW_PAD_S[1]))
    out, t = [], a
    for s0, s1 in R14.merge(sorted(slow)):
        s0, s1 = max(s0, a), min(s1, b)
        if s0 > t:
            out.append((t, s0, 1.0))
        out.append((s0, s1, SLOW))
        t = s1
    if t < b:
        out.append((t, b, 1.0))
    return out


def frame_plan(rep, k, view):
    """Output frames: [(simulated time, speed, held)], from LEAD_S before transfer k's first check to LEAD_S before
    the next one's, the first frame held FIRST_HOLD_S (full view) and the last HOLD_END_S."""
    tube, start, rel, end = transfers(rep)[k]
    a, b = start - LEAD_S, end - LEAD_S
    wins = speed_windows(rep, a, b, view)
    plan = []
    if view == "hero":
        plan += [(a, 1.0, True)] * round(FIRST_HOLD_S * FPS)
    for t0, t1, sp in wins:
        t = t0
        while t < t1 - 1e-9:
            plan.append((t, sp, False))
            t += sp / FPS
    plan.append((b, wins[-1][2], False))
    plan += [(b, wins[-1][2], True)] * round(HOLD_END_S * FPS)
    return plan, (a, b), wins, (tube, start, rel, end)


def state_index(tape, t):
    return min(max(bisect.bisect_right(tape.t, t + 1e-9) - 1, 0), len(tape.t) - 1)


def close_path(rep, cell, idx, item, tube, a, b):
    """The close-up's aim per recorded state: on the item at its source until its lift starts, then just below the
    pinch while it is carried, then on the item at its destination from the lowering on; smoothed forward and
    backward (t014's FOCUS_TAU_S), so the camera pans without lag. The azimuth is fixed per clip: from the side of
    the line from source to destination, on the full view's side. Simulator state, rendering only."""
    m = cell.model
    d = mujoco.MjData(m)
    tape = rep["tape"]
    spec = CLOSE[item]
    length = labware.ITEMS_BY_NAME[item].length
    b_id = cell.tube_body[tube]

    def item_point(j):
        m.body_pos[:] = tape.pose_at(tape.t[j])[0]
        d.qpos[:] = tape.qpos[j]
        mujoco.mj_kinematics(m, d)
        return d.xpos[b_id] + d.xmat[b_id].reshape(3, 3)[:, 2] * spec["aim"] * length
    j0, j1 = state_index(tape, a), state_index(tape, b)
    ph = phase_times(rep, a, b)
    t_lift = ph.get("lift", [b])[0]
    t_lower = ph.get("lower", ph.get("place_approach", [b]))[0]
    src, dst = item_point(j0), item_point(j1)
    raw = []
    for j in range(len(tape.t)):
        t = tape.t[j]
        if t < t_lift:
            raw.append(src)
        elif t < t_lower:
            p = np.array(tape.pinch[j], float)
            raw.append(np.array([p[0], p[1], max(src[2], p[2] - spec["drop"])]))
        else:
            raw.append(dst)
    raw = np.array(raw)
    alpha = 1 - math.exp(-R14.SNAP_DT / FOCUS_TAU_S)
    out = raw.copy()
    for j in range(1, len(out)):
        out[j] = out[j - 1] + alpha * (out[j] - out[j - 1])
    for j in range(len(out) - 2, -1, -1):
        out[j] = out[j + 1] + alpha * (out[j] - out[j + 1])
    m.body_pos[:] = cell.nominal_body_pos
    mid = (src[:2] + dst[:2]) / 2
    radial = math.degrees(math.atan2(-mid[1], -mid[0]))
    hero = np.array(R14.HERO_CAM["pos"][:2])
    best = None
    for az in (radial + 90.0, radial - 90.0):           # the camera on the side nearer the full view's camera
        fwd = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))])
        cam = mid - fwd
        dist = float(np.linalg.norm(cam - hero))
        if best is None or dist < best[0]:
            best = (dist, az)
    return out, best[1], spec


# --- checks on the shown states --------------------------------------------------------------------------------------
def upright_check(cell, states, hide=()):
    """No item lying or fallen: every shown item's tilt from the vertical, over every rendered state."""
    worst, where = 0.0, None
    for n, st in enumerate(states):
        for name, (tilt, z) in REC.item_tilts(cell, st[1]).items():
            if name in hide:
                continue
            if tilt > worst:
                worst, where = tilt, [n, name]
    return {"limit_deg": UPRIGHT_DEG, "worst_tilt_deg": round(worst, 3), "at": where, "ok": worst <= UPRIGHT_DEG}


# --- one clip ----------------------------------------------------------------------------------------------------------
def hud_at(rep, k, item, tube, rel):
    rec_t = rep["record"]["transfers"][k]
    err = rec_t["seat_xy_err_mm"]
    rep_t = rep["row"]["transfers"][k]
    if f"{err:.2f}" != f"{rep_t['seat_xy_err_mm']:.2f}" or not rec_t.get("placed_ok"):
        raise ValueError("the shown placement differs from the record, or the transfer is not placed correctly")

    def at(t, speed):
        done = rel is not None and t >= rel - 1e-9
        line2 = f"Placed {int(done)} / 1" + (f" · {err:.2f} mm from the slot centre" if done else "")
        return {"t": t, "line1": [(ITEM_TEXT[item], "white"), (R14.speed_label(speed), "white")],
                "line2": (line2, "white"), "step": None}
    at.source = (f"{rep['run']}/jobs.jsonl, {item} job {rep['index']}: transfers[{k}].seat_xy_err_mm and "
                 f"placed_ok (the replay equal to the shown precision)")
    return at


def run_clip(cell, name, spec, rep, k, why_k, out, size, posters_only, quick, keep, samples, full_cam="hero"):
    info = {"clip": name, "item": spec["item"], "view": spec["view"], "why": spec["why"], "run": rep["run"],
            "job": rep["index"], "seed_base": rep["seed_base"], "transfer": k, "transfer_chosen": why_k,
            "replay_check": rep["check"]["status"], "setup_check": rep["setup_check"]["status"],
            "size": list(size), "fps": FPS}
    started = time.perf_counter()
    if not rep["matched"]:
        info.update(ok=False, usable=False, error="replay not matched to its record: not rendered")
        return info
    rep["k"] = k
    plan, (a, b), wins, (tube, start, rel, end) = frame_plan(rep, k, spec["view"])
    tape = rep["tape"]
    idx = [state_index(tape, t) for t, _, _ in plan]
    if spec["view"] == "closeup":
        focus, az, cs = close_path(rep, cell, idx, spec["item"], tube, a, b)
    states_all = []
    for j in idx:
        bp, bq = tape.pose_at(tape.t[j])
        pose = bp if np.array_equal(bq, cell.model.body_quat) else (bp, bq)
        if spec["view"] == "closeup":
            states_all.append((pose, tape.qpos[j], focus[j], cs["dist"], az, cs["el"], cs["fovy"]))
        else:
            states_all.append((pose, tape.qpos[j], None, None))
    if posters_only:
        if spec["view"] == "hero":
            poster_n = 0
        else:
            t_p = phase_times(rep, a, b).get("close", [a])[1]
            poster_n = next(n for n, (t, _, held) in enumerate(plan) if t >= t_p)
        frames = [poster_n]
    else:
        frames = list(range(len(plan)))
        poster_n = 0 if spec["view"] == "hero" else next(
            n for n, (t, _, _) in enumerate(plan) if t >= phase_times(rep, a, b).get("close", [a])[1])
    first, where = R14.unique_runs([idx[n] for n in frames])
    states = [states_all[frames[n]] for n in first]
    flat = [(s[0] if not isinstance(s[0], tuple) else s[0][0],) + tuple(s[1:]) for s in states]
    info["upright_check"] = upright_check(cell, flat)
    if spec["view"] == "hero":
        info["full_camera"] = {"mode": full_cam, **full_camera(spec["item"], full_cam)}
        info["view_check"] = R14.view_check(cell, flat, full_camera(spec["item"], full_cam), size,
                                            list(REC.T.PAIRS[spec["item"]]) if full_cam == "item" else list(cfg.RACKS))
    if not info["upright_check"]["ok"]:
        info.update(ok=False, usable=False, error=f"an item leans more than {UPRIGHT_DEG} degrees: not rendered")
        return info
    print(f"  {name}: {len(plan)} frames ({len(plan) / FPS:.1f} s), {len(states)} distinct states to render; "
          f"upright {info['upright_check']['worst_tilt_deg']} deg; view {info.get('view_check')}", flush=True)
    scene_dir = out / "_scene"
    if not (scene_dir / "scene.json").exists() or json.loads((scene_dir / "scene.json").read_text()).get(
            "job") != [rep["item"], rep["index"], full_cam]:
        if scene_dir.exists():
            shutil.rmtree(scene_dir)
        sc = export_item_scene(cell, rep, scene_dir, full_camera(spec["item"], full_cam))
        sc["job"] = [rep["item"], rep["index"], full_cam]
        (scene_dir / "scene.json").write_text(json.dumps(sc))
    R14.BLENDER_SCRIPT = BLENDER_SCRIPT           # this process only: t014's runner calls t040's scene
    stream = {"name": name, "states": states, "view": spec["view"], "size": size}
    views, timing = R14.blender_views(cell, out, [stream], {spec["view"]: samples or (8 if quick else
                                                                                       SAMPLES[spec["view"]])}, 1)
    hud = R14.Hud(size)
    at = hud_at(rep, k, spec["item"], tube, rel)
    folder = out / f"_frames_{name}"
    folder.mkdir(parents=True, exist_ok=True)
    on_screen = set()
    poster = out / f"{name}_poster.png"
    for n_k, n in enumerate(frames):
        t, sp, held = plan[n]
        img = R14.load_rgb(views[name][where[n_k]])
        if n == 0 and spec["view"] == "hero":
            start = out / f"{name}_start.png"                # the first frame without the overlay
            Image.fromarray(img).save(start)
        it = at(t, sp)
        on_screen |= R14.panel_strings(it) | {R14.FOOTER}
        frame = R14.compose_hud(hud, size, img, None, it, R14.FOOTER)
        if n == poster_n:
            frame.save(poster)
        if not posters_only:
            frame.save(folder / f"f{n_k:05d}.jpg", quality=R14.JPEG_QUALITY)
    for p in (out / f"_bl_{name}", ):
        shutil.rmtree(p, ignore_errors=True)
    (out / f"_poses_{name}.npz").unlink(missing_ok=True)
    banned = sorted(s for s in on_screen if R14.banned(s))
    info.update({"on_screen": sorted(on_screen), "banned_on_screen": banned, "poster": poster.name,
                 "poster_sha256": R14.sha(poster), "poster_frame": poster_n,
                 "sim_window": [round(a, 3), round(b, 3)], "item_body": tube, "item_fill": rep["fills"][tube],
                 "speed_windows": [[round(x, 3), round(y, 3), s] for x, y, s in wins],
                 "frames": len(plan), "video_s": round(len(plan) / FPS, 1),
                 "distinct_states_rendered": len(states), "blender_timing": timing,
                 "placement_shown": at.source})
    if spec["view"] == "closeup":
        info["close_up"] = {"azimuth_deg": round(az, 1), **cs}
    if posters_only:
        shutil.rmtree(folder, ignore_errors=True)
        info.update(ok=True, usable=False, not_usable_because=["poster only (development)"])
    else:
        mp4 = out / f"{name}.mp4"
        R14.encode(folder, mp4, "MEDIUM", BITRATE_KBPS, keep)
        why_not = ["quick render"] if quick else []
        info.update({"ok": True, "usable": not why_not and not banned, "not_usable_because": why_not,
                     "file": mp4.name, "bytes": mp4.stat().st_size, "sha256": R14.sha(mp4),
                     "bitrate_kbps": BITRATE_KBPS, "over_d24_clip_limit": mp4.stat().st_size > CLIP_LIMIT_MB * 1e6})
    info["wall_s"] = round(time.perf_counter() - started, 1)
    (out / f"{name}.json").write_text(json.dumps({
        "clip": name, "file": info.get("file"), "sha256": info.get("sha256"), "bytes": info.get("bytes"),
        "evidence": "rendered media from a replayed simulation run (D49)" + (
            "" if info.get("usable") else "; development render, not usable"),
        "what": spec["why"], "run": rep["run"], "item": rep["item"], "clean_job": rep["index"], "transfer": k,
        "seed_base": rep["seed_base"], "replay_check": rep["check"]["status"],
        "setup_check": rep["setup_check"]["status"]}, indent=1))
    return info


# --- the top card's job clips (owner, via the Main Reviewer: as the tube top video, T021) -----------------------------
# One whole clean job per item size, back to back, in the full view at 2x, with the tube top video's overlay: line 1
# the job, its item count and the speed; line 2 "Bottle n of N placed · x mm from the slot centre" (owner, step 3: an
# ordinal count); each job ends on a 1.5 s hold reading "All N placed · worst x mm", from the record (checked against
# the replay to the shown precision).
JOB_CLIPS = {"bottles_job": {"segments": ["bottle100", "bottle250"],
                             "why": "the top card's media bottle clip: one whole 100 mL job, then one whole 250 mL "
                                    "job, full view, 2x"},
             "cryo2_job": {"segments": ["cryo2"],
                           "why": "the top card's cryovial clip: one whole cryovial job, full view, 2x"}}
JOB_SPEED, JOB_HOLD_S = 2.0, 1.5
JOB_TEXT = {"bottle100": ("100 mL bottle job", "bottles"), "bottle250": ("250 mL bottle job", "bottles"),
            "cryo2": ("2 mL cryovial job", "cryovials")}
# --job-cam near (development proposal for the cryovial): the hero camera's direction and lens, aimed at the centre of
# the item's two holders at NEAR_Z and moved in to NEAR_DIST_M, so the holders and the gripper over them fill the frame.
NEAR_DIST_M, NEAR_Z = 1.35, 0.10
# --job-cam inset (development proposal): the owner's full view, plus a close-up inset at the top right that follows
# the gripper (t014's single-panel inset, INSET of the frame, and its pinch_focus aim), so small items stay readable
# while the whole job shows. Per item: the free camera's distance (m) and elevation (deg), the aim's drop below the
# pinch and its lowest height (m, so the holder shows under a small item); the azimuth and smoothing as t014's.
# Reviewer (step 2): the cryovial's clips use the inset (the vials are not readable in the full view alone); the
# bottles' clips do not.
JOB_CAM = {"bottles_job": "hero", "cryo2_job": "inset"}
INSET_ITEMS = ("cryo2",)
INSET_VIEW = {"bottle100": (0.70, -30.0, 0.09, 0.07), "bottle250": (0.80, -30.0, 0.10, 0.09),
              "cryo2": (0.40, -38.0, 0.06, 0.03)}


STILLS = None          # --stills (development, with --posters): frame numbers of the video to render
INSET_NEAR_M = 0.15     # the inset follows the gripper while within this (xy) of one of the item's holders' centres


def inset_focus(tape, item, drop, floor):
    """t014's pinch_focus with an item's own drop and floor: the gripper led by VIEW lead_s, smoothed both ways.
    Reviewer (step 3): the inset keeps showing the item's holders. Where the gripper is farther than INSET_NEAR_M
    from both of the item's holders (the look and park poses, the end hold), the aim is held on the holder the
    gripper last worked at (the last one it was near), or before that on the nearer one, at the floor height."""
    pinch = np.array(tape.pinch)
    lead = int(round(R14.VIEW["lead_s"] / R14.SNAP_DT))
    raw = pinch[np.minimum(np.arange(len(pinch)) + lead, len(pinch) - 1)].copy()
    raw[:, 2] = np.maximum(floor, raw[:, 2] - drop)
    centres = [np.array(cfg.RACKS[h][1][:2], float) for h in REC.T.PAIRS[item]]
    last = None
    for k in range(len(raw)):
        d = [float(np.hypot(*(raw[k, :2] - c))) for c in centres]
        if min(d) <= INSET_NEAR_M:
            last = int(np.argmin(d))
        else:
            raw[k, :2] = centres[int(np.argmin(d)) if last is None else last]
            raw[k, 2] = floor
    alpha = 1 - math.exp(-R14.SNAP_DT / FOCUS_TAU_S)
    out = raw.copy()
    for k in range(1, len(out)):
        out[k] = out[k - 1] + alpha * (out[k] - out[k - 1])
    for k in range(len(out) - 2, -1, -1):
        out[k] = out[k + 1] + alpha * (out[k] - out[k + 1])
    return out


def inset_stream(sname, tape, item, samples, poses, size, hide=()):
    """The close-up inset's Blender stream: per rendered state (tape sample, body poses) the free camera on the
    gripper (inset_focus with the item's INSET_VIEW), at t014's inset size."""
    dist, el, drop, floor = INSET_VIEW[item]
    focus = inset_focus(tape, item, drop, floor)
    cu = []
    for j, pose in zip(samples, poses):
        f = focus[j]
        az = math.degrees(math.atan2(-f[1], -f[0])) + R14.VIEW["az_offset_deg"]
        cu.append((pose, tape.qpos[j], f, dist, az, el))
    return {"name": sname, "states": cu, "view": "closeup", "hide": list(hide),
            "size": (round(size[0] * R14.INSET), round(size[1] * R14.INSET))}


def job_camera(item, mode):
    if mode in ("hero", "inset"):
        return dict(R14.HERO_CAM)
    src, dst = REC.T.PAIRS[item]
    c = (np.array(cfg.RACKS[src][1]) + np.array(cfg.RACKS[dst][1])) / 2
    target = np.array([c[0], c[1], NEAR_Z])
    d = np.array(R14.HERO_CAM["pos"]) - np.array(R14.HERO_CAM["target"])
    pos = target + d / np.linalg.norm(d) * NEAR_DIST_M
    return {"pos": tuple(float(x) for x in pos), "target": tuple(float(x) for x in target),
            "fovy": R14.HERO_CAM["fovy"], "fstop": R14.HERO_CAM["fstop"]}


def job_hud(rep, item):
    """The overlay of one job segment (t014's hero_hud for items): per transfer its last release from the memory log,
    the placement error from the record; the held summary from the record, the replay equal to the shown precision."""
    rec, row = rep["record"]["transfers"], rep["row"]["transfers"]
    worst_rec = max(t["seat_xy_err_mm"] for t in rec)
    n_ok = sum(1 for t in rec if t.get("placed_ok"))
    # owner (step 3): an ordinal count, so the line does not read as a success rate
    summary = (f"All {n_ok} placed" if n_ok == len(rec) else f"{n_ok} of {len(rec)} placed") + \
        f" · worst {worst_rec:.2f} mm"
    if f"{worst_rec:.2f}" != f"{max(t['seat_xy_err_mm'] for t in row):.2f}" or \
            n_ok != sum(1 for t in row if t.get("placed_ok")):
        raise ValueError(f"job summary: the record ({summary}) and the replay differ at the shown precision")
    placed = [(x[2], t["seat_xy_err_mm"]) for x, t in zip(transfers(rep), rec) if t.get("placed_ok")]
    title, noun = JOB_TEXT[item]
    one = noun[:-1].capitalize()

    def at(t, held=False):
        done = [p for p in placed if p[0] is not None and p[0] <= t + 1e-9]
        line2 = (f"{one} {len(done)} of {len(rec)} placed · {done[-1][1]:.2f} mm from the slot centre" if done
                 else f"{len(rec)} {noun} to place")
        return {"t": t, "line1": [(title, "white"), (f"{len(rec)} {noun}", "white"),
                                  (R14.speed_label(JOB_SPEED), "white")],
                "line2": (summary if held else line2, "white"), "step": None}
    at.summary = {"text": summary, "source": f"{rep['run']}/jobs.jsonl, {item} job {rep['index']}: "
                  "transfers[].placed_ok and max transfers[].seat_xy_err_mm (the replay equal to the shown precision)"}
    return at


def run_job_clip(cell, name, reps, out, size, posters_only, quick, keep, samples, cam_mode="hero"):
    """One top-card clip: each segment's whole job (tape start to end) at JOB_SPEED, then JOB_HOLD_S held with the
    summary. Each segment gets its own scene (the job's own fills) and its own Blender pass; the frames are joined.
    Posters only: frame 0 (the page's poster, the holders as the job starts) and, per segment, the frame 0.5 s after
    its second carry starts (T021's poster moment: the gripper over the holders)."""
    spec = JOB_CLIPS[name]
    info = {"clip": name, "kind": "clean_job", "view": "hero", "camera_mode": cam_mode, "why": spec["why"],
            "size": list(size), "fps": FPS, "speed": JOB_SPEED, "segments": []}
    started = time.perf_counter()
    bad = [f"{r['item']} job {r['index']}" for r in reps if not r["matched"]]
    if bad:
        info.update(ok=False, usable=False, error=f"replay not matched to its record ({', '.join(bad)}): not rendered")
        return info
    hud = R14.Hud(size)
    folder = out / f"_frames_{name}"
    folder.mkdir(parents=True, exist_ok=True)
    on_screen, n_out, timings, poster = set(), 0, [], out / f"{name}_poster.png"
    still_off = 0
    for si, rep in enumerate(reps):
        item, tape = rep["item"], rep["tape"]
        a, b = tape.t[0], tape.t[-1]
        plan, t = [], a
        while t < b:
            plan.append((t, False))
            t += JOB_SPEED / FPS
        plan.append((b, False))
        plan += [(b, True)] * round(JOB_HOLD_S * FPS)
        at = job_hud(rep, item)
        pp = [r["t"] for r in rep["memory"] if r["checkpoint"] == "pre_place"]
        k_mid = next((k for k, (x, _) in enumerate(plan) if len(pp) > 1 and x >= pp[1] + 0.5), len(plan) // 2)
        frames = ([0] if si == 0 else []) + [k_mid] if posters_only else list(range(len(plan)))
        if posters_only and STILLS is not None:     # development: chosen frames, numbered as in the video
            frames = sorted({k - still_off for k in STILLS if 0 <= k - still_off < len(plan)}
                            | ({0} if si == 0 else set()))
            still_off += len(plan)
            if not frames:
                continue
        if quick:
            frames = frames[:round(10 * FPS / JOB_SPEED)]
        idx = [state_index(tape, plan[k][0]) for k in frames]
        first, where = R14.unique_runs(idx)
        states = [(tape.body_pos, tape.qpos[idx[n]], None, None) for n in first]
        cam = job_camera(item, cam_mode)
        streams = [{"name": f"{name}_{si}", "states": states, "view": "hero", "size": size}]
        if cam_mode == "inset":
            streams.append(inset_stream(f"{name}_{si}_inset", tape, item, [idx[n] for n in first],
                                        [tape.body_pos] * len(first), size))
        seg = {"item": item, "run": rep["run"], "job": rep["index"], "seed_base": rep["seed_base"],
               "replay_check": rep["check"]["status"], "setup_check": rep["setup_check"]["status"],
               "sim_window": [round(a, 3), round(b, 3)], "frames": len(plan), "summary": at.summary,
               "upright_check": upright_check(cell, states),
               "view_check": R14.view_check(cell, states, cam, size, list(REC.T.PAIRS[item]) if cam_mode != "hero"
                                            else list(cfg.RACKS))}
        info["segments"].append(seg)
        if not seg["upright_check"]["ok"]:
            info.update(ok=False, usable=False, error=f"an item leans more than {UPRIGHT_DEG} degrees: not rendered")
            return info
        print(f"  {name} [{item} job {rep['index']}]: {len(plan)} frames, {len(states)} distinct states; upright "
              f"{seg['upright_check']['worst_tilt_deg']} deg; view {seg['view_check']}", flush=True)
        scene_dir = out / "_scene"
        shutil.rmtree(scene_dir, ignore_errors=True)
        sc = export_item_scene(cell, rep, scene_dir, cam)
        sc["job"] = [item, rep["index"], "job", cam_mode]
        (scene_dir / "scene.json").write_text(json.dumps(sc))
        R14.BLENDER_SCRIPT = BLENDER_SCRIPT
        sname = f"{name}_{si}"
        views, timing = R14.blender_views(cell, out, streams, {v: samples or (8 if quick else SAMPLES[v])
                                                               for v in ("hero", "closeup")}, 1)
        timings.append(timing)
        for n_k, k in enumerate(frames):
            t, held = plan[k]
            img = R14.load_rgb(views[sname][where[n_k]])
            if si == 0 and k == 0:
                Image.fromarray(img).save(out / f"{name}_start.png")      # the first frame without the overlay
            it = at(t, held)
            on_screen |= R14.panel_strings(it) | {R14.FOOTER}
            ins = R14.load_rgb(views[f"{sname}_inset"][where[n_k]]) if cam_mode == "inset" else None
            frame = R14.compose_hud(hud, size, img, ins, it, R14.FOOTER)
            if si == 0 and k == 0:
                frame.save(poster)
            if posters_only and k == k_mid:
                frame.save(out / f"{name}_{si}_mid.png")
            if posters_only and STILLS is not None:
                frame.save(out / f"{name}_still_{still_off - len(plan) + k:05d}.png")
            if not posters_only:
                frame.save(folder / f"f{n_out:05d}.jpg", quality=R14.JPEG_QUALITY)
                n_out += 1
        seg["held_frames"] = [n_out - round(JOB_HOLD_S * FPS), n_out - 1] if not posters_only else None
        for st in streams:
            shutil.rmtree(out / f"_bl_{st['name']}", ignore_errors=True)
            (out / f"_poses_{st['name']}.npz").unlink(missing_ok=True)
    banned = sorted(s for s in on_screen if R14.banned(s))
    info.update({"on_screen": sorted(on_screen), "banned_on_screen": banned, "poster": poster.name,
                 "poster_sha256": R14.sha(poster), "poster_frame": 0, "start_still": f"{name}_start.png",
                 "camera": job_camera(reps[0]["item"], cam_mode), "blender_timing": timings})
    if posters_only:
        shutil.rmtree(folder, ignore_errors=True)
        info.update(ok=True, usable=False, not_usable_because=["poster only (development)"])
    else:
        mp4 = out / f"{name}.mp4"
        R14.encode(folder, mp4, "MEDIUM", BITRATE_KBPS, keep)
        why_not = (["quick render"] if quick else []) + (["proposed camera"] if cam_mode == "near" else [])
        info.update({"ok": True, "usable": not why_not and not banned, "not_usable_because": why_not,
                     "frames": n_out, "video_s": round(n_out / FPS, 1), "file": mp4.name,
                     "bytes": mp4.stat().st_size, "sha256": R14.sha(mp4), "bitrate_kbps": BITRATE_KBPS,
                     "over_d24_clip_limit": mp4.stat().st_size > CLIP_LIMIT_MB * 1e6})
    info["wall_s"] = round(time.perf_counter() - started, 1)
    (out / f"{name}.json").write_text(json.dumps({
        "clip": name, "file": info.get("file"), "sha256": info.get("sha256"), "bytes": info.get("bytes"),
        "evidence": "rendered media from replayed simulation runs (D49)" + (
            "" if info.get("usable") else "; development render, not usable"),
        "what": spec["why"], "segments": [{k: s[k] for k in ("item", "run", "job", "seed_base", "replay_check",
                                                             "setup_check", "summary")} for s in info["segments"]]},
        indent=1))
    return info


# --- problem clips (owner, page layout: a block per item in Handling Problems) ------------------------------------------
# One fault case per item type and kind, from a t034_faults run, in the full view (T027), with the tube failure clips'
# overlay (line 1: the problem, the item, the speed; line 2: the state in its colour, FAILURE, RESPONSE, then
# RECOVERED or MADE SAFE, with the result once the case has ended) and their rings and outlines (t014's clip_marks,
# drawn larger in the full view as T027). Every time comes from the replayed run's memory log or record.
SHORT = {"bottle100": "bottle", "bottle250": "bottle", "cryo2": "cryovial"}
HOLDER = {"bottle100": "plate", "bottle250": "plate", "cryo2": "rack"}
# The state words on screen (owner, via the Main Reviewer, 15 December 2026): the page's outcome words "Recovered" and
# "Made Safe", and the state line in the same case.
WORD = {"running": "Running", "failure": "Failure", "response": "Response", "recovered": "Recovered",
        "made_safe": "Made Safe"}


def fault_title(kind, item):
    """The clip's title, the page's name for the problem (owner, 15 December 2026): "Missing Bottle", "Missing
    Cryovial", "Destination Not Empty", "Plate Moved During the Job", "Rack Moved During the Job"."""
    return FAULT[kind]["title"].format(It=SHORT[item].capitalize(), Hold=HOLDER[item].capitalize())
FAULT = {
    "missing": {"title": "Missing {It}", "want": "completed", "why": "a {item} missing from its source slot: the "
                "camera sees the empty slot, the robot skips it and places the next one",
                "lead_hold_s": 1.5, "holds": [("resp", 1.0)],
                "marks": [{"ring": ("src",), "colour": "red", "from": "fail", "to": "resp", "hold_s": 0.5},
                          {"pulse": ("src",), "colour": "red", "at": "resp"},
                          {"ring": ("next",), "colour": "green", "from": "resp", "to": ("mem", "grasp", "next")},
                          {"ring": ("next",), "colour": "green", "from": "done", "hold_s": 1.0}]},
    "blocked": {"title": "Destination Not Empty", "want": "returned_reported", "why": "the {item}'s destination slot "
                "is already taken: the camera sees it before the carry, the robot returns the {item} to its own slot, "
                "notifies the operator and places the next one",
                "lead_hold_s": 1.5, "holds": [("resp", 1.0), ("done", 1.0)],
                "marks": [{"ring": ("blocker",), "colour": "red", "from": "fail", "to": "done", "hold_s": 0.5},
                          {"pulse": ("tube",), "colour": "red", "at": "resp"},
                          {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.5}]},
    "moved": {"title": "{Hold} Moved During the Job", "want": "completed", "why": "a {item} holder is moved and turned during the "
              "job: the camera finds it again and the job finishes",
              "lead_hold_s": 0.0, "holds": [("fail", 1.2), ("resp", 1.2)], "fast": 4.0, "fast_pad_s": (3.0, 1.5),
              "marks": [{"outline": "rack_before", "colour": "amber", "from": "fail", "to": "resp", "hold_s": 1.0},
                        {"outline": "rack_found", "colour": "green", "from": "resp", "to": "done", "hold_s": 0.5},
                        {"ring": ("tube",), "colour": "green", "from": "done", "hold_s": 1.0}]},
}
FULL_RING_SCALE, FULL_RING_PX = R14.FULL_RING_SCALE, R14.FULL_RING_PX


# A blocked case whose returned item passed its check at the first try (no re-seat before the operator is notified).
BLOCKED_PLAIN = ["destination_not_empty", "returned_to_source", "operator_notified"]


def choose_case(run, item, kind, index=None):
    """(case index, why) from the fault run's record: `index`, or the first case of the kind with the expected class
    (missing: completed; blocked: returned_reported, returned at the first try, the follow-up placed; moved: completed,
    every item placed)."""
    rows = [json.loads(x) for x in (Path(run) / "cases.jsonl").read_text().splitlines() if x.strip()]
    rows = [r for r in rows if r.get("item") == item and r.get("kind") == kind and "error" not in r]
    if index is not None:
        return index, "chosen by --case"
    want = FAULT[kind]["want"]
    for r in rows:
        ok = r.get("class") == want and (kind != "blocked" or ((r.get("follow_up") or {}).get("ok") and
                                                               r.get("actions") == BLOCKED_PLAIN)) and \
            (kind != "moved" or r.get("placed_seated") == r.get("placed") == r["params"]["transfers"])
        if ok:
            return r["index"], f"the run's first {kind} case of class {want}" + (
                ", returned at the first try (actions " + " > ".join(BLOCKED_PLAIN) + "), follow-up placed"
                if kind == "blocked" else ", every item placed and seated" if kind == "moved" else "")
    raise ValueError(f"no {kind} case of class {want} for {item} in {run}")


def fault_side(rep):
    """The replayed case as t014's mark code reads a side (row, memory, tape, kind). For a moved holder the clip
    follows the first item placed after the move (as t014's moved clip, clip-only keys added after the check)."""
    row = dict(rep["row"])
    if rep["kind"] == "moved":
        mem, t_m = rep["memory"], row["moved_at_s"]
        for t in row["transfers"]:
            rel = [r["t"] for r in mem if r.get("tube") == t["tube"] and r["checkpoint"] == "release"
                   and r["t"] >= t_m]
            if rel and (t.get("outcome") or "").startswith("placed"):
                row.update(tube=t["tube"], source=list(R14.tube_slot(t["tube"])), outcome=t["outcome"],
                           seat_xy_err_mm=t.get("seat_xy_err_mm"))
                break
    return {"row": row, "memory": rep["memory"], "tape": rep["tape"], "kind": rep["kind"], "index": rep["index"],
            "slip_log": rep.get("slip_log")}


def first_after(tape, t, phase):
    return next((x for x, ph in zip(tape.t, tape.phase) if x >= t and ph == phase), t)


def fault_stages(side, item):
    """The named times (simulated seconds) and the state line's schedule [(t, label, colour, source)]."""
    row, mem, tape = side["row"], side["memory"], side["tape"]
    tube, kind = row["tube"], side["kind"]
    t0, t_end = tape.t[0], tape.t[-1]
    it, hold = SHORT[item], HOLDER[item]

    def m(cp, who=None, after=0.0):
        who = tube if who is None else who
        return next((r["t"] for r in mem if r.get("tube") == who and r["checkpoint"] == cp and r["t"] >= after - 1e-9),
                    None)
    if kind == "missing":
        t_fail, t_resp = t0, m("pre_pick")
        nxt = R14.next_tube(side)
        t_done = first_after(tape, m("release", nxt, t_resp), "retract")
        sched = [(t_fail, f"{WORD['failure']} · {it} missing from its slot", "amber", "fault set up before the job"),
                 (t_resp, f"{WORD['response']} · empty slot skipped", "blue",
                  f"memory pre_pick of {tube} at {t_resp:.3f} s"),
                 (t_done, f"{WORD['recovered']} · next {it} placed", "green", f"release of {nxt}, then the retract")]
        f = row.get("follow_up") or {}
        end = f" · {f['seat_xy_err_mm']:.2f} mm from the slot centre" if f.get("seat_xy_err_mm") is not None else ""
    elif kind == "blocked":
        t_fail, t_resp = t0, m("destination_not_empty")
        t_done = m("operator_notified") or m("operator")     # "operator": notified after a re-seat (--case only)
        sched = [(t_fail, f"{WORD['failure']} · destination slot not empty", "amber", "fault set up before the job"),
                 (t_resp, f"{WORD['response']} · {it} returned to its own slot", "blue",
                  f"memory destination_not_empty at {t_resp:.3f} s"),
                 (t_done, f"{WORD['made_safe']} · {it} returned, operator notified", "amber",
                  f"memory operator_notified at {t_done:.3f} s")]
        end = f" · next {it} placed" if (row.get("follow_up") or {}).get("ok") else ""
    else:
        rack = row["params"]["rack"]
        which = "destination" if rack == REC.T.PAIRS[item][1] else "source"
        t_fail = row["moved_at_s"]
        t_resp = next(r["t"] for r in mem if r["checkpoint"] == "rack_relocate" and r.get("rack") == rack)
        t_done = first_after(tape, m("release", after=t_resp), "retract")
        sched = [(t0, WORD["running"], "neutral", "clip start"),
                 (t_fail, f"{WORD['failure']} · {which} {hold} moved and turned", "amber",
                  f"record moved_at_s {t_fail:.3f} s"),
                 (t_resp, f"{WORD['response']} · camera search: {hold} found again", "blue",
                  f"memory rack_relocate at {t_resp:.3f} s"),
                 (t_done, f"{WORD['recovered']} · job continues", "green", f"release of {tube}, then the retract")]
        n_s, n_all = row["placed_seated"], row["params"]["transfers"]
        # once the case has ended the line reads "Recovered · job finished, all N placed" (it replaces "job
        # continues"); the ordinal wording of the job clips (owner, step 3), not "n / N"
        end = {"replace": f"{WORD['recovered']} · job finished, " + (
            f"all {n_all} placed" if n_s == n_all else f"{n_s} of {n_all} placed")}
    return {"fail": t_fail, "resp": t_resp, "done": t_done, "end_t": t_end}, sched, end


def fault_plan(spec, side, stages):
    """Output frames [(t, speed or None while held, held)]: real time, or for a moved holder FAULT["moved"]["fast"]
    outside the window from fast_pad_s[0] before the move to fast_pad_s[1] after the first placement after it; the
    opening held lead_hold_s, the named holds, the end held HOLD_END_S."""
    tape = side["tape"]
    a, b = tape.t[0], tape.t[-1]
    if side["kind"] != "moved":
        a = min(r["t"] for r in side["memory"] if r["checkpoint"] == "pre_pick") - LEAD_S
        segs = [(a, b, 1.0)]
    else:
        pa, pb = spec["fast_pad_s"]
        w0, w1 = max(a, stages["fail"] - pa), min(b, stages["done"] + pb)
        segs = [(a, w0, spec["fast"]), (w0, w1, 1.0), (w1, b, spec["fast"])]
    plan = [(a, None, True)] * round(spec["lead_hold_s"] * FPS)
    holds = sorted((stages[k], s) for k, s in spec["holds"])
    for t0, t1, sp in segs:
        t = t0
        while t < t1 - 1e-9:
            while holds and holds[0][0] <= t:
                plan += [(holds[0][0], None, True)] * round(holds[0][1] * FPS)
                holds.pop(0)
            plan.append((t, sp, False))
            t += sp / FPS
    plan.append((b, segs[-1][2], False))
    plan += [(b, None, True)] * round(HOLD_END_S * FPS)
    return plan, (a, b), segs


def fault_hud(spec, item, sched, end_text, t_end):
    last = [R14.speed_label(1.0), "white"]

    def at(t, speed):
        if speed is not None:
            last[:] = [R14.speed_label(speed), "amber" if speed < 1 else "white"]
        label, colour = sched[0][1], sched[0][2]
        for ts, lab, col, _ in sched:
            if t >= ts - 1e-9:
                label, colour = lab, col
        if t >= t_end - 1e-9:
            label = end_text["replace"] if isinstance(end_text, dict) else label + end_text
        line1 = [(spec["title"], "white"), (ITEM_TEXT[item], "white")] + ([tuple(last)] if speed is not None else [])
        return {"t": t, "line1": line1, "line2": (label, colour), "step": None}
    return at


def run_fault_clip(cell, name, spec, rep, why_case, out, size, posters_only, quick, keep, samples):
    item, kind = spec["item"], spec["kind"]
    fs = FAULT[kind]
    info = {"clip": name, "item": item, "kind": kind, "view": "hero", "why": spec["why"], "run": rep["run"],
            "case": rep["index"], "case_chosen": why_case, "seed_base": rep["seed_base"],
            "replay_check": rep["check"]["status"], "setup_check": rep["setup_check"]["status"], "size": list(size),
            "fps": FPS, "record": {k: rep["record"].get(k) for k in ("class", "outcome", "word", "follow_up",
                                                                    "placed", "placed_seated", "params")}}
    started = time.perf_counter()
    if not rep["matched"]:
        info.update(ok=False, usable=False, error="replay not matched to its record: not rendered")
        return info
    side = fault_side(rep)
    stages, sched, end_text = fault_stages(side, item)
    plan, (a, b), segs = fault_plan(fs, side, stages)
    tape = side["tape"]
    idx = [state_index(tape, t) for t, _, _ in plan]
    hide = [rep["row"]["tube"]] if kind == "missing" else []       # T031: the removed item is not drawn
    states_all = []
    for j in idx:
        bp, bq = tape.pose_at(tape.t[j])
        states_all.append((bp if np.array_equal(bq, cell.model.body_quat) else (bp, bq), tape.qpos[j], None, None))
    # posters: frame 0 (the page's poster), and as development stills the response and the end (the last frame)
    k_resp = next(n for n, (x, _, held) in enumerate(plan) if x >= stages["resp"] - 1e-9 and not held)
    stills = {0: "poster", min(k_resp + round(0.5 * FPS), len(plan) - 1): "resp", len(plan) - 1: "end"}
    frames = sorted(stills) if posters_only else list(range(len(plan)))
    first, where = R14.unique_runs([idx[n] for n in frames])
    states = [states_all[frames[n]] for n in first]
    flat = [(s[0] if not isinstance(s[0], tuple) else s[0][0],) + tuple(s[1:]) for s in states]
    info["upright_check"] = upright_check(cell, flat, set(hide))
    cam = full_camera(item, "hero")
    info["view_check"] = R14.view_check(cell, flat, cam, size, list(cfg.RACKS))
    if not info["upright_check"]["ok"]:
        info.update(ok=False, usable=False, error=f"an item leans more than {UPRIGHT_DEG} degrees: not rendered")
        return info
    print(f"  {name}: {len(plan)} frames ({len(plan) / FPS:.1f} s), {len(states)} distinct states to render; "
          f"upright {info['upright_check']['worst_tilt_deg']} deg; view {info['view_check']}", flush=True)
    scene_dir = out / "_scene"
    key = [item, kind, rep["index"]]
    if not (scene_dir / "scene.json").exists() or json.loads((scene_dir / "scene.json").read_text()).get("job") != key:
        shutil.rmtree(scene_dir, ignore_errors=True)
        sc = export_item_scene(cell, rep, scene_dir, cam)
        sc["job"] = key
        (scene_dir / "scene.json").write_text(json.dumps(sc))
    R14.BLENDER_SCRIPT = BLENDER_SCRIPT
    stream = {"name": name, "states": states, "view": "hero", "size": size, "hide": [f"{h}_" for h in hide]}
    streams = [stream]
    if item in INSET_ITEMS:            # reviewer (step 2): the cryovial's clips add the gripper-following inset
        streams.append(inset_stream(f"{name}_inset", tape, item, [idx[frames[n]] for n in first],
                                    [s[0] for s in states], size, stream["hide"]))
    views, timing = R14.blender_views(cell, out, streams, {v: samples or (8 if quick else SAMPLES[v])
                                                           for v in ("hero", "closeup")}, 1)
    hud, at = R14.Hud(size), fault_hud(dict(fs, title=fault_title(kind, item)), item, sched, end_text, b)
    rack = (rep["row"].get("params") or {}).get("rack")       # the moved holder (moved cases)
    mspec = {"marks": [dict(mk, outline=(mk["outline"], rack)) if "outline" in mk else mk for mk in fs["marks"]],
             "ring_scale": FULL_RING_SCALE}
    frame_k = lambda t: next((n for n, (x, _, _) in enumerate(plan) if x >= t - 1e-9), len(plan) - 1)  # noqa: E731
    marks = R14.clip_marks(mspec, side, cell.model, frame_k, stages)
    campose = (np.asarray(cam["pos"], float), R14.look_mat(cam["pos"], cam["target"]))
    folder = out / f"_frames_{name}"
    folder.mkdir(parents=True, exist_ok=True)
    poster = out / f"{name}_poster.png"
    on_screen = set()
    for n_k, n in enumerate(frames):
        t, sp, held = plan[n]
        img = R14.load_rgb(views[name][where[n_k]])
        ins = R14.load_rgb(views[f"{name}_inset"][where[n_k]]) if item in INSET_ITEMS else None
        it = at(t, sp)
        it["rings"] = marks(n, tape.qpos[idx[n]], campose, size, cam["fovy"])
        it["ring_px"] = FULL_RING_PX
        on_screen |= R14.panel_strings(it) | {R14.FOOTER}
        frame = R14.compose_hud(hud, size, img, ins, it, R14.FOOTER)
        if n == 0:
            frame.save(poster)
        elif posters_only:
            frame.save(out / f"{name}_{stills[n]}.png")
        if not posters_only:
            frame.save(folder / f"f{n_k:05d}.jpg", quality=R14.JPEG_QUALITY)
    for nm in (name, f"{name}_inset"):
        shutil.rmtree(out / f"_bl_{nm}", ignore_errors=True)
        (out / f"_poses_{nm}.npz").unlink(missing_ok=True)
    banned = sorted(s for s in on_screen if R14.banned(s))
    info.update({"on_screen": sorted(on_screen), "banned_on_screen": banned, "poster": poster.name,
                 "poster_sha256": R14.sha(poster), "poster_frame": 0, "hidden": hide,
                 "sim_window": [round(a, 3), round(b, 3)], "speed_segments": [[round(x, 3), round(y, 3), s]
                                                                             for x, y, s in segs],
                 "stages": {k: round(v, 3) for k, v in stages.items()},
                 "state_schedule": [[round(t, 3), lab, src] for t, lab, _, src in sched], "end_text": end_text,
                 "frames": len(plan), "video_s": round(len(plan) / FPS, 1), "distinct_states_rendered": len(states),
                 "blender_timing": timing})
    if posters_only:
        shutil.rmtree(folder, ignore_errors=True)
        info.update(ok=True, usable=False, not_usable_because=["poster only (development)"])
    else:
        mp4 = out / f"{name}.mp4"
        R14.encode(folder, mp4, "MEDIUM", BITRATE_KBPS, keep)
        why_not = ["quick render"] if quick else []
        info.update({"ok": True, "usable": not why_not and not banned, "not_usable_because": why_not,
                     "file": mp4.name, "bytes": mp4.stat().st_size, "sha256": R14.sha(mp4),
                     "bitrate_kbps": BITRATE_KBPS, "over_d24_clip_limit": mp4.stat().st_size > CLIP_LIMIT_MB * 1e6})
    info["wall_s"] = round(time.perf_counter() - started, 1)
    (out / f"{name}.json").write_text(json.dumps({
        "clip": name, "file": info.get("file"), "sha256": info.get("sha256"), "bytes": info.get("bytes"),
        "evidence": "rendered media from a replayed simulation run (D49)" + (
            "" if info.get("usable") else "; development render, not usable"),
        "what": spec["why"], "run": rep["run"], "item": item, "kind": kind, "case": rep["index"],
        "seed_base": rep["seed_base"], "replay_check": rep["check"]["status"],
        "setup_check": rep["setup_check"]["status"]}, indent=1))
    return info


def choose_whole_job(run, item, job=None):
    """(job, why) for a whole-job clip, read from the run's record before any replay (as T021 chose its jobs): the
    first job in the record's order in which every transfer was placed correctly with no re-seat or other action,
    no recovery, no check trip and no gate failure. --job overrides it."""
    if job is not None:
        return job, "chosen by --job"
    rows = [json.loads(x) for x in (Path(run) / "jobs.jsonl").read_text().splitlines() if x.strip()]
    rows = [r for r in rows if r.get("item") == item]
    n_clean = 0
    first = None
    for r in rows:
        ts = r.get("transfers") or []
        if ts and all(t.get("placed_ok") and not t.get("actions") and not t.get("recovery") and not t.get("tripped")
                      and not t.get("gate_failures") for t in ts):
            n_clean += 1
            first = r["index"] if first is None else first
    if first is None:
        return rows[0]["index"], "the first job (no job with every transfer placed without a re-seat or recovery)"
    return first, (f"the first job in the record with every transfer placed and no re-seat, recovery, check trip or "
                   f"gate failure ({n_clean} of {len(rows)} jobs are such)")


def parse_map(s, cast=str):
    return {k: cast(v) for k, v in (x.split("=", 1) for x in s.split(",") if x)} if s else {}


def main():
    args = sys.argv[1:]

    def opt(flag, default=None):
        if flag in args:
            k = args.index(flag)
            v = args[k + 1]
            del args[k:k + 2]
            return v
        return default

    def flag(f):
        if f in args:
            args.remove(f)
            return True
        return False
    runs = parse_map(opt("--runs"))
    fault_runs = parse_map(opt("--fault-runs"))
    jobs = parse_map(opt("--job"), int)
    cases = parse_map(opt("--case"), int)
    wanted = parse_map(opt("--transfer"), int)
    clips_arg = opt("--clips")
    size_arg = opt("--size")
    samples = opt("--samples")
    full_cam = opt("--full-cam", "hero")
    job_cam = opt("--job-cam")
    global STILLS
    st = opt("--stills")
    STILLS = [int(x) for x in st.split(",")] if st else None
    check_only, posters, quick, keep, listing = (flag("--check-only"), flag("--posters"), flag("--quick"),
                                                 flag("--keep-frames"), flag("--list"))
    table = clip_table(REC.ITEMS)
    table.update({n: {"item": None, "kind": "clean_job", "view": "hero", "why": s["why"]}
                  for n, s in JOB_CLIPS.items()})
    if listing:
        for n, s in table.items():
            print(f"{n:18s} {s['kind']:9s} {s['view']:8s} {s['why']}" + ("   [page]" if n in PAGE_CLIPS else ""))
        return
    if len(args) != 1 or not (runs or fault_runs):
        sys.exit(__doc__)
    names = clips_arg.split(",") if clips_arg else [n for n in PAGE_CLIPS if (
        (n in JOB_CLIPS and all(i in runs for i in JOB_CLIPS[n]["segments"])) or
        (n not in JOB_CLIPS and (table[n]["kind"] == "clean" and table[n]["item"] in runs or
                                 table[n]["kind"] != "clean" and table[n]["item"] in fault_runs)))]
    unknown = [n for n in names if n not in table]
    if unknown:
        sys.exit(f"unknown clips {unknown}; see --list")
    kinds = {"clean" if table[n]["kind"] in ("clean", "clean_job") else "faults" for n in names}
    if len(kinds) != 1:
        sys.exit("clean clips and problem clips replay different runs: render them in separate invocations")
    out = Path(args[0]).resolve()
    out.mkdir(parents=True, exist_ok=True)
    size = tuple(int(v) for v in size_arg.split("x")) if size_arg else (R14.QUICK_SIZE if quick else SIZE)
    started = time.perf_counter()
    manifest = {"clips": [], "size": list(size), "fps": FPS, "quick": quick, "posters_only": posters,
                "runs": runs, "fault_runs": fault_runs}
    # what each clip replays: (item, kind, index) and why that one
    need, why = {}, {}
    for n in names:
        s = table[n]
        if s["kind"] == "clean_job":
            for it in JOB_CLIPS[n]["segments"]:
                k, w = choose_whole_job(runs[it], it, jobs.get(it))
                need.setdefault(n, []).append((runs[it], it, "clean", k))
                why[(it, "clean", k)] = w
        elif s["kind"] == "clean":
            j, tr, w = choose_job(runs[s["item"]], s["item"], jobs.get(s["item"]), wanted.get(s["item"]))
            need[n] = [(runs[s["item"]], s["item"], "clean", j)]
            why[(s["item"], "clean", j)] = (tr, w)
        else:
            c, w = choose_case(fault_runs[s["item"]], s["item"], s["kind"], cases.get(f"{s['item']}_{s['kind']}"))
            need[n] = [(fault_runs[s["item"]], s["item"], s["kind"], c)]
            why[(s["item"], s["kind"], c)] = w
    reps, checks = {}, []
    for n in names:
        for run, it, kind, k in need[n]:
            if (it, kind, k) in reps:
                continue
            rep = REC.replay(run, it, kind, k, scratch=str(out / "_cell"))
            print("  " + REC.summary(rep), flush=True)
            reps[(it, kind, k)] = rep
            rec_t = rep["record"].get("transfers") or []
            checks.append({"run": rep["run"], "item": it, "kind": kind, "index": k, "seed_base": rep["seed_base"],
                           "chosen": why[(it, kind, k)], "check": rep["check"], "setup_check": rep["setup_check"],
                           "replay_wall_s": rep["wall_s"],
                           "record": {x: rep["record"].get(x) for x in ("class", "outcome", "follow_up", "placed",
                                                                        "placed_seated") if x in rep["record"]},
                           "transfers": [{x: t.get(x) for x in ("tube", "outcome", "placed_ok", "seat_xy_err_mm",
                                                                "robot_cycle_s")} for t in rec_t]})
    (out / "replay_check.json").write_text(json.dumps(checks, indent=1, default=str))
    ok = sum(c["check"]["status"] == "matched" and c["setup_check"]["status"] == "matched" for c in checks)
    print(f"{ok}/{len(checks)} replays matched their records", flush=True)
    if check_only:
        return
    cell = REC.STATE["cell"]
    smp = int(samples) if samples else None
    for name in names:
        s = table[name]
        rs = [reps[(it, kind, k)] for _, it, kind, k in need[name]]
        if s["kind"] == "clean_job":
            info = run_job_clip(cell, name, rs, out, size, posters, quick, keep, smp, job_cam or JOB_CAM[name])
        elif s["kind"] == "clean":
            k, w = why[(s["item"], "clean", rs[0]["index"])]
            info = run_clip(cell, name, s, rs[0], k, w, out, size, posters, quick, keep, smp, full_cam)
        else:
            info = run_fault_clip(cell, name, s, rs[0], why[(s["item"], s["kind"], rs[0]["index"])], out, size,
                                  posters, quick, keep, smp)
        manifest["clips"].append(info)
        (out / "render_manifest.json").write_text(json.dumps(manifest, indent=1, default=str))
        print(f"  {name}: {'ok' if info['ok'] else info.get('error')} "
              f"{info.get('video_s')} s video, {info.get('bytes', 0) / 1e6:.2f} MB, {info.get('wall_s')} s wall",
              flush=True)
    shutil.rmtree(out / "_scene", ignore_errors=True)
    manifest["wall_s"] = round(time.perf_counter() - started, 1)
    (out / "render_manifest.json").write_text(json.dumps(manifest, indent=1, default=str))
    n_ok = sum(c["ok"] for c in manifest["clips"])
    n_use = sum(bool(c.get("usable")) for c in manifest["clips"])
    total = sum(c.get("bytes", 0) for c in manifest["clips"]) / 1e6
    print(f"{n_ok}/{len(names)} clips rendered, {n_use} usable, total {total:.1f} MB", flush=True)


if __name__ == "__main__":
    main()
