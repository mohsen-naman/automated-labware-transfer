"""T037 step 2 dataset: the v5 agent's proposal crops from T037 scenes (tools/t037_scene.py), both D455 cameras, with
truth labels.

Usage:
  .venv/bin/python tools/t037_dataset.py <out dir> --split train|val --range A-B [--none-keep 0.3]
      [--views k1,k5,k10,n10,clean,stress]
  .venv/bin/python tools/t037_dataset.py <out dir> --world t024 --split train|val --range A-B [--per-scene 2]
      [--conditions depth1,depth2,combined]   (step 4: exactly these T029 conditions per scene, no clean view)
Development splits only (t037_scene.SPLITS; "test" is refused here: it is the held-out evaluation split).
Writes <out dir>/<split>_<A>_<B>.npz (crops as uint8, size measurements, labels, meta) and a .jsonl with one line per
scene and view (the holders found against the truth, proposal and label counts).

Views of one scene (Main Reviewer's decision f, step 1 review): "k1" one noisy D455 frame per camera (what v5 sees in
a look); "k5" and "k10": the per-pixel mean of the finite depth readings of the first 5 or 10 frames (and the mean
colour), as the table map's averaged reference would give it; "n10" (added after the T033 step 3 input): the table
map's identification input, the nearest finite reading per pixel of 10 frames (docs/T033-table-map-design.md, "Frame
window"), with the newest frame's colour (v5 itself then drops flying pixels and smooths the heights, as the map does).
All from one stream of 10 frames per camera (sim/camera_stream.py, noise "d455", the scene's seed). The averaged and
nearest views are augmentation: train only by default (k1, k5, k10). A part made with other views than the default is
written as <split>_<A>_<B>_<views>.npz.

Each crop is made exactly as the runtime agent makes it (supervisor/agent_id_v5.py: views_points, FusedOrtho, locate,
proposals), from the rendered frames and the cameras' calibrations; a proposal the arm hides from both cameras is not
labelled (the agent does not classify it). Truth is used only for labels:
  slot proposal   the object whose base centre lies within the slot's disc and low (standing in the holder), else none
  free proposal   the object whose pixels (in the camera each cell came from: the exact segmentation render of that
                  camera) cover at least half the proposal's cells, else none
Empty-slot crops are many and alike: a share --none-keep of them is kept (recorded).
"""
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "sim"), str(ROOT / "controller"), str(ROOT / "supervisor"), str(ROOT / "tools")]

import numpy as np  # noqa: E402

import agent_id_v5 as ag  # noqa: E402
import labware as lw  # noqa: E402
import t024_eval as te  # noqa: E402
import t037_scene as t5  # noqa: E402

CLS = {c: k for k, c in enumerate(lw.CLASSES)}
VIEW_K = {"k1": 1, "k5": 5, "k10": 10, "n10": 10, "clean": 1, "stress": 1}
VIEW_CODE = {"k1": 1, "k5": 5, "k10": 10, "n10": 110, "clean": 120, "stress": 130}
# meta column 2: frames, plus 100 for the nearest reading; 120 the exact render; 130 + k the exact render under stress
# condition STRESS[k]; 200 + k a T024-world view under te.CONDITIONS[k] (--world t024)
# D83 (v5a, the data-mix fix): the exact render ("clean") and T029-style stress views of the same scenes, so the agent
# does not depend on the D455's noise; the stress levels are T029's (tools/t024_eval.py)
STRESS = ("depth1", "depth2", "pose", "bright", "colour", "combined")


def nearest(frames, k):
    """The table map's window: the nearest finite reading per pixel of the first k frames (NaN where none), the
    newest frame's colour."""
    D = np.stack([f.depth for f in frames[:k]]).astype(np.float32)
    with np.errstate(invalid="ignore"):
        depth = np.fmin.reduce(D, axis=0)
    return depth.astype(np.float32), frames[k - 1].rgb


def averaged(frames, k):
    """The first k frames of one camera: depth as the mean of the finite readings per pixel (NaN where none), colour
    as their mean."""
    if k == 1:
        return frames[0].depth, frames[0].rgb
    D = np.stack([f.depth for f in frames[:k]]).astype(np.float32)
    fin = np.isfinite(D)
    n = fin.sum(axis=0)
    with np.errstate(invalid="ignore", divide="ignore"):
        depth = np.where(n > 0, np.where(fin, D, 0).sum(axis=0) / np.maximum(n, 1), np.nan).astype(np.float32)
    rgb = np.mean(np.stack([f.rgb for f in frames[:k]]).astype(np.float32), axis=0).round().astype(np.uint8)
    return depth, rgb


def noise_scale(k):
    """The D455 model's noise: 75 % of the variance static, 25 % temporal (docs/T032-d455-model.md): averaging k
    frames leaves sqrt(0.75 + 0.25 / k) of sigma."""
    return math.sqrt(0.75 + 0.25 / k)


NEAREST_NOISE_SCALE = 1.0   # the nearest of 10: the temporal part's spread drops to 0.59 of itself (sigma x 0.92) but
                            # the reading is biased nearer by 1.54 temporal sigmas (0.77 sigma); v5's bands are kept
                            # at the single frame's sigma (both measured on normal draws, development arithmetic)


def pose_error5(calib, rng):
    """te.pose_error for a v5 calibration: the calibration off by te.POSE_ERR_MM and te.POSE_ERR_DEG."""
    dpos = rng.normal(size=3)
    dpos *= te.POSE_ERR_MM / 1000 / np.linalg.norm(dpos)
    dR = te._rot(rng.normal(size=3), math.radians(te.POSE_ERR_DEG))
    bad = ag.CameraCalib(calib.pos + dpos, dR @ calib.rot, 50.0, (calib.w, calib.h))
    bad.f, bad.cx, bad.cy, bad._rx, bad._ry = calib.f, calib.cx, calib.cy, calib._rx, calib._ry
    return bad


def stressed(rgb, depth, calib, cond, rng, gain_sign=1):
    """One T029 stress condition on an exact view (tools/t024_eval.py's levels)."""
    if cond in ("depth1", "depth2", "combined"):
        depth = te.depth_noise(depth, te.DEPTH_SIGMA_MM[1 if cond == "depth2" else 0], rng)
    if cond in ("pose", "combined"):
        calib = pose_error5(calib, rng)
    if cond == "bright":
        rgb = np.clip(rgb.astype(np.float32) * (1 + gain_sign * te.GAIN), 0, 255).astype(np.uint8)
    if cond in ("colour", "combined"):
        rgb = np.clip(rgb.astype(np.float32) * rng.uniform(1 - te.GAIN, 1 + te.GAIN, 3), 0, 255).astype(np.uint8)
    return rgb, depth, calib


def view_input(frames, vn):
    if vn.startswith("n"):
        d, c = nearest(frames, VIEW_K[vn])
        return d, c, NEAREST_NOISE_SCALE
    d, c = averaged(frames, VIEW_K[vn])
    return d, c, noise_scale(VIEW_K[vn])


def make_views(s, sc, fr, cal, robot, vn, ideal=None, rng=None):
    """The views of one kind; for "clean" and "stress" the exact render (no noise_scale: the agent keeps its D455 noise
    model, as it would on any camera), "stress" under one condition (returned as views[0]["stress"])."""
    q = robot.joint_reading(s.data)
    views = []
    cond = STRESS[int(rng.integers(len(STRESS)))] if vn == "stress" else None
    sign = 1 if (rng is not None and rng.random() < 0.5) else -1
    for name in t5.CAMERAS:
        if vn in ("clean", "stress"):
            rgb, depth, calib = ideal[name]["rgb"], ideal[name]["depth"].copy(), cal[name]
            depth[depth > 5.0] = np.nan
            if cond:
                rgb, depth, calib = stressed(rgb, depth, calib, cond, rng, sign)
            views.append({"name": name, "calib": calib, "depth": depth, "rgb": rgb, "mask": robot.mask(calib, q),
                          **({"stress": cond} if cond else {})})
            continue
        depth, rgb, ns = view_input(fr[name], vn)
        views.append({"name": name, "calib": cal[name], "depth": depth, "rgb": rgb, "mask": robot.mask(cal[name], q),
                      "noise_scale": ns})
    return views


def label_proposals(s, props, lab, om, truth, ideal):
    """Truth labels for proposals: class index, pose (0 standing, 1 lying, -1 none), object name."""
    m = s.model
    body_name = {b: n for n, b in s.obj_body.items()}
    objs = {o["name"]: o for o in truth["objects"]}
    body = np.full(om.pix.shape, -1, np.int64)
    for k, name in enumerate(t5.CAMERAS):
        seg = ideal[name]["seg"].reshape(-1)
        sel = (om.cam == k) & (om.pix >= 0)
        g = seg[om.pix[sel]]
        body[sel] = np.where(g >= 0, m.geom_bodyid[np.clip(g, 0, None)], -1)
    out = []
    for p in props:
        if p["kind"] == "slot":
            best = None
            for o in truth["objects"]:
                if o["xyz"][2] > 0.02:
                    continue
                dist = math.hypot(o["xyz"][0] - p["centre"][0], o["xyz"][1] - p["centre"][1])
                if dist <= p["radius"] and (best is None or dist < best[0]):
                    best = (dist, o)
            if best is None:
                out.append((CLS["none"], -1, None))
            else:
                o = best[1]
                out.append((CLS[o["class"]], 0 if o["pose"] == "standing" else 1, o["name"]))
        else:
            sel = lab == p["label_id"]
            b = body[sel]
            ids, cnt = np.unique(b[b >= 0], return_counts=True)
            if len(ids) == 0:
                out.append((CLS["none"], -1, None))
                continue
            top = int(ids[cnt.argmax()])
            if top in body_name and cnt.max() >= 0.5 * sel.sum():
                o = objs[body_name[top]]
                out.append((CLS[o["class"]], 0 if o["pose"] == "standing" else 1, o["name"]))
            else:
                out.append((CLS["none"], -1, None))
    return out


def view_proposals(views, types=None):
    """The runtime agent's steps up to the classifier: (om, holders, proposals not hidden, ortho labels)."""
    types = types or ag.RACK_TYPES
    with np.errstate(all="ignore"):
        om = ag.ortho_map(views, "first")          # step 4: with the slot crops' colour fill when ag.FILL_COLOUR
        om, racks = ag.locate(views, types=types, om=om)
        props, lab = ag.proposals(om, racks, types)
    keep = []
    for p in props:
        if p["kind"] == "slot":
            rt = types[racks[p["rack"]]["type"]]
            rad, z0 = rt.pitch / 2, rt.base_t
            p["radius"] = rt.pitch / 2 - 0.001
        else:
            rad, z0 = float(p["feat"][2]) * 0.2 / 2 + 0.01, 0.0
        if not ag.hidden_in_all(views, p["centre"], rad, z0, ag.HIDDEN_TOP_M):
            keep.append(p)
    return om, racks, keep, lab


def t024_world(out, split, a, b, none_keep, per_scene=2, only=None):
    """D83 (v5a): crops of the T024 world (tools/t024_scene.py: one overhead camera rack_rgbd, v4's five racks), made
    by v5's own steps (one view, the T024 holder table lw.RACK_TYPES) under T029's conditions: each scene clean and
    under per_scene - 1 other conditions drawn from te.CONDITIONS (arm and liquid change the scene as T029 does).
    T024 development seeds (tools/t024_scene.py SPLITS train or val; never T029's or the T037 comparison's).
    Labels: tools/t024_dataset.py's label_proposals (truth through the camera's segmentation; slots by distance)."""
    import agent_id as ag4
    import t024_dataset as tds4
    import t024_scene as ts
    if split not in ("train", "val"):
        sys.exit("t024 world: train or val only")
    rng = np.random.default_rng(ts.SPLITS[split] + 9_000_000 + a)
    calib = ag4.CameraCalib.from_config()
    X, F, Y, Q, META = [], [], [], [], []
    t0 = time.perf_counter()
    robot = None
    tag = "_t024w" + ("-" + "-".join(only) if only else "")
    with open(out / f"{split}_{a}_{b}{tag}.jsonl", "w") as fh:
        for i in range(a, b + 1):
            seed = ts.SPLITS[split] + i
            sc = ts.draw(seed, split, i)
            conds = (list(only) if only else
                     ["clean"] + list(rng.choice([c for c in te.CONDITIONS if c != "clean"], per_scene - 1, replace=False)))
            base = None
            for cond in conds:
                sc2 = sc
                if cond in ("arm", "liquid"):
                    sc2 = json.loads(json.dumps(sc))
                    if cond == "arm":
                        sc2["arm_pan"], _, _ = te.arm_over_a_rack(sc2, rng)
                    else:
                        for o in sc2["objects"]:
                            o["liquid_rgba"] = list(te.NEW_LIQUIDS[int(rng.integers(len(te.NEW_LIQUIDS)))])
                    s = ts.Scene(sc2)
                    rgb, depth, segid = s.render()
                else:
                    if base is None:
                        s0 = ts.Scene(sc)
                        base = (s0, *s0.render())
                    s, rgb, depth, segid = base
                cal = calib
                if cond in ("depth1", "depth2", "combined"):
                    depth = te.depth_noise(depth, te.DEPTH_SIGMA_MM[0 if cond == "depth1" else 1], rng)
                if cond in ("pose", "combined"):
                    cal, _ = te.pose_error(calib, rng)
                if cond == "bright":
                    rgb = np.clip(rgb.astype(np.float32) * (1 + (te.GAIN if rng.random() < 0.5 else -te.GAIN)), 0,
                                  255).astype(np.uint8)
                if cond in ("colour", "combined"):
                    rgb = np.clip(rgb.astype(np.float32) * rng.uniform(1 - te.GAIN, 1 + te.GAIN, 3), 0,
                                  255).astype(np.uint8)
                if robot is None or robot.m is not s.model:
                    robot = ag4.RobotMask(s.model)
                mk = robot.mask(cal, robot.joint_reading(s.data))
                cal5 = ag.CameraCalib(cal.pos, cal.rot, 50.0, (cal.w, cal.h))
                cal5.f, cal5.cx, cal5.cy, cal5._rx, cal5._ry = cal.f, cal.cx, cal.cy, cal._rx, cal._ry
                views = [{"name": "rack_rgbd", "calib": cal5, "depth": depth, "rgb": rgb, "mask": mk}]
                om, racks, props, lab = view_proposals(views, lw.RACK_TYPES)
                labels, _ = tds4.label_proposals(s, props, lab, om, segid)
                kept = 0
                for p, (c, pose, name) in zip(props, labels):
                    if p["kind"] == "slot" and c == CLS["none"] and rng.random() > none_keep:
                        continue
                    X.append(np.round(np.clip(p["crop"], 0, 1) * 255).astype(np.uint8))
                    F.append(p["feat"])
                    Y.append(c)
                    Q.append(pose)
                    META.append((i, 0 if p["kind"] == "slot" else 1, 200 + te.CONDITIONS.index(cond), int(cond == "arm")))
                    kept += 1
                fh.write(json.dumps({"index": i, "seed": seed, "condition": cond, "holders": len(racks),
                                     "checked": sum(bool(r["checked"]) for r in racks), "proposals": len(props),
                                     "kept": kept}) + "\n")
                fh.flush()
                print(f"t024w {split} {i} {cond}: {len(props)} proposals, {kept} kept ({time.perf_counter() - t0:.0f} s)",
                      flush=True)
    np.savez_compressed(out / f"{split}_{a}_{b}{tag}.npz", x=np.stack(X), f=np.stack(F), y=np.array(Y, np.int64),
                        pose=np.array(Q, np.int64), meta=np.array(META, np.int64), none_keep=none_keep,
                        views=np.array(["t024w"]))


def main():
    args = sys.argv[1:]
    out = Path(args[0])
    out.mkdir(parents=True, exist_ok=True)
    split = args[args.index("--split") + 1]
    if "--world" in args and args[args.index("--world") + 1] == "t024":
        a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
        none_keep = float(args[args.index("--none-keep") + 1]) if "--none-keep" in args else 0.3
        per = int(args[args.index("--per-scene") + 1]) if "--per-scene" in args else 2
        only = args[args.index("--conditions") + 1].split(",") if "--conditions" in args else None
        t024_world(out, split, a, b, none_keep, per, only)
        return
    t5.check_split(split)
    if split == "test":
        sys.exit("the test split is the held-out evaluation (tools/t037_eval.py); no dataset from it")
    a, b = (int(x) for x in args[args.index("--range") + 1].split("-"))
    none_keep = float(args[args.index("--none-keep") + 1]) if "--none-keep" in args else 0.3
    vnames = (args[args.index("--views") + 1].split(",") if "--views" in args
              else (["k1", "k5", "k10"] if split == "train" else ["k1"]))
    kmax = max(VIEW_K[v] for v in vnames)
    default = ["k1", "k5", "k10"] if split == "train" else ["k1"]
    tag = "" if vnames == default else "_" + "-".join(vnames)
    rng = np.random.default_rng(t5.SPLITS[split] + 7_000_000 + a + (0 if not tag else 500_000))
    cal = t5.calibs()
    X, F, Y, Q, META = [], [], [], [], []
    t0 = time.perf_counter()
    with open(out / f"{split}_{a}_{b}{tag}.jsonl", "w") as fh:
        for i in range(a, b + 1):
            seed = t5.SPLITS[split] + i
            sc = t5.draw(seed, split, i)
            s = t5.Scene(sc)
            fr = s.frames(kmax, seed=seed)
            ideal = s.ideal()
            truth = s.truth(ideal)
            robot = ag.RobotMask(s.model)
            for vi, vn in enumerate(vnames):
                views = make_views(s, sc, fr, cal, robot, vn, ideal, rng)
                code = VIEW_CODE[vn] + (STRESS.index(views[0]["stress"]) if "stress" in views[0] else 0)
                om, racks, props, lab = view_proposals(views)
                labels = label_proposals(s, props, lab, om, truth, ideal)
                kept = 0
                for p, (c, pose, name) in zip(props, labels):
                    if p["kind"] == "slot" and c == CLS["none"] and rng.random() > none_keep:
                        continue
                    X.append(np.round(np.clip(p["crop"], 0, 1) * 255).astype(np.uint8))
                    F.append(p["feat"])
                    Y.append(c)
                    Q.append(pose)
                    META.append((i, 0 if p["kind"] == "slot" else 1, code, int(sc["arm"]["mode"] != "home")))
                    kept += 1
                fh.write(json.dumps({
                    "index": i, "view": vn, "stress": views[0].get("stress"), "seed": seed, "arm_mode": sc["arm"]["mode"],
                    "holders": [{"type": r["type"], "centre": r["centre"], "checked": r["checked"],
                                 "orientation": r["orientation"]} for r in racks],
                    "truth_holders": [{"type": r["type"], "centre": r["centre_true"]} for r in truth["racks"]],
                    "objects": len(truth["objects"]), "proposals": len(props), "kept": kept,
                    "labels": {c: sum(1 for l in labels if l[0] == CLS[c]) for c in lw.CLASSES}}, default=float) + "\n")
                fh.flush()
                print(f"{split} {i} {vn}: {len(props)} proposals, {kept} kept ({time.perf_counter() - t0:.0f} s)",
                      flush=True)
    np.savez_compressed(out / f"{split}_{a}_{b}{tag}.npz", x=np.stack(X), f=np.stack(F), y=np.array(Y, np.int64),
                        pose=np.array(Q, np.int64), meta=np.array(META, np.int64), none_keep=none_keep,
                        views=np.array(vnames))


if __name__ == "__main__":
    main()
